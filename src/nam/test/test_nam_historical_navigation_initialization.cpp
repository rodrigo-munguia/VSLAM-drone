/**
 * NAM-A2a.6b2b.3 Gate A: historical navigation initialization assembly.
 */

#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>

#include <gtest/gtest.h>

#include "historical_navigation_initialization.hpp"
#include "nam_config.hpp"
#include "navigation_filter.hpp"
#include "navigation_initialization.hpp"
#include "quaternion_math.hpp"

using nam::HistoricalAttitudeStatus;
using nam::HistoricalInitAssemblyStatus;
using nam::HistoricalInitializationUncertaintyConfig;
using nam::HistoricalNavigationInitialEstimate;
using nam::HistoricalPositionStatus;
using nam::HistoricalReadinessResult;
using nam::HistoricalReadinessStatus;
using nam::NamConfig;
using nam::NavigationFilter;
using nam::NavigationState;
using nam::PositionInitializationPath;
using nam::Timestamp;
using nam::build_historical_navigation_initial_estimate;
using nam::construct_initial_quaternion_covariance;
using nam::initialize_navigation_from_historical_estimate;
using nam::kCovSymmetryTol;
using nam::kNavStateDim;
using nam::kOmegaIdx0;
using nam::kPosIdx0;
using nam::kQuatIdx0;
using nam::kUnitQuatTol;
using nam::kVelIdx0;
using nam::nam_params_yaml_contains_required_keys;
using nam::nam_params_yaml_filename;
using nam::quat_align_sign;
using nam::quat_exp_map;
using nam::quat_normalize;

namespace
{

constexpr Timestamp kMs = 1000000LL;
constexpr double kAbsTol = 1e-11;

double g_state_err = 0.0;
double g_cov_err = 0.0;

arma::vec::fixed<3> v3(double a, double b, double c)
{
  return arma::vec::fixed<3>({a, b, c});
}

double max_abs_mat(const arma::mat & A, const arma::mat & B)
{
  return arma::abs(A - B).max();
}

double max_abs_vec(const arma::vec & a, const arma::vec & b)
{
  return arma::abs(a - b).max();
}

double min_eig(const arma::mat & P)
{
  arma::vec e;
  arma::eig_sym(e, 0.5 * (P + P.t()));
  return e.min();
}

int numerical_rank(const arma::mat & M, double tol = 1e-10)
{
  arma::vec s;
  arma::svd(s, M);
  int r = 0;
  const double scale = std::max(1.0, s.max());
  for (arma::uword i = 0; i < s.n_elem; ++i) {
    if (s(i) > tol * scale) {
      ++r;
    }
  }
  return r;
}

arma::vec::fixed<4> nontrivial_q()
{
  arma::vec::fixed<3> phi({0.15, -0.1, 0.25});
  arma::vec::fixed<4> q;
  quat_exp_map(phi, q);
  return q;
}

HistoricalInitializationUncertaintyConfig distinct_uncertainty()
{
  HistoricalInitializationUncertaintyConfig u;
  u.sigma_att_x = 0.11;
  u.sigma_att_y = 0.22;
  u.sigma_att_z = 0.33;
  u.sigma_pos_x = 1.1;
  u.sigma_pos_y = 2.2;
  u.sigma_pos_z = 3.3;
  u.sigma_v = 4.4;
  u.sigma_omega = 0.77;
  return u;
}

HistoricalReadinessResult make_ready_xyz(
  Timestamp t0,
  const arma::vec::fixed<4> & q,
  const arma::vec::fixed<3> & p,
  const arma::vec::fixed<3> & v)
{
  HistoricalReadinessResult r;
  r.status = HistoricalReadinessStatus::Ready;
  r.candidate = t0;
  r.position_path = PositionInitializationPath::Xyz;
  r.attitude.status = HistoricalAttitudeStatus::Ok;
  r.attitude.t0 = t0;
  r.attitude.q_initial = q;
  r.attitude.slope_rad_s = v3(0.1, 0.2, 0.3);
  r.position_xyz.status = HistoricalPositionStatus::Ok;
  r.position_xyz.t0 = t0;
  r.position_xyz.p_W = p;
  r.position_xyz.v_W = v;
  return r;
}

HistoricalReadinessResult make_ready_split(
  Timestamp t0,
  const arma::vec::fixed<4> & q,
  const arma::vec::fixed<3> & p,
  const arma::vec::fixed<3> & v,
  bool preassemble)
{
  HistoricalReadinessResult r;
  r.status = HistoricalReadinessStatus::Ready;
  r.candidate = t0;
  r.position_path = PositionInitializationPath::XyAltitude;
  r.attitude.status = HistoricalAttitudeStatus::Ok;
  r.attitude.t0 = t0;
  r.attitude.q_initial = q;
  r.attitude.slope_rad_s = v3(0.05, -0.1, 0.15);
  r.split_position.horizontal.status = HistoricalPositionStatus::Ok;
  r.split_position.horizontal.t0 = t0;
  r.split_position.horizontal.p_xy(0) = p(0);
  r.split_position.horizontal.p_xy(1) = p(1);
  r.split_position.horizontal.v_xy(0) = v(0);
  r.split_position.horizontal.v_xy(1) = v(1);
  r.split_position.vertical.status = HistoricalPositionStatus::Ok;
  r.split_position.vertical.t0 = t0;
  r.split_position.vertical.altitude = p(2);
  r.split_position.vertical.v_z = v(2);
  r.has_assembled_translation = preassemble;
  if (preassemble) {
    r.assembled_translation.p_W = p;
    r.assembled_translation.v_W = v;
  }
  return r;
}

arma::mat reference_covariance(
  const arma::vec::fixed<4> & q_unit,
  const HistoricalInitializationUncertaintyConfig & uncertainty)
{
  arma::mat::fixed<4, 4> P_qq;
  if (!construct_initial_quaternion_covariance(q_unit, uncertainty.R_theta(), P_qq)) {
    return arma::mat();
  }
  arma::mat P(kNavStateDim, kNavStateDim, arma::fill::zeros);
  P.submat(kQuatIdx0, kQuatIdx0, kQuatIdx0 + 3, kQuatIdx0 + 3) = P_qq;
  P.submat(kOmegaIdx0, kOmegaIdx0, kOmegaIdx0 + 2, kOmegaIdx0 + 2) =
    uncertainty.P_omega();
  P.submat(kPosIdx0, kPosIdx0, kPosIdx0 + 2, kPosIdx0 + 2) =
    uncertainty.P_position();
  P.submat(kVelIdx0, kVelIdx0, kVelIdx0 + 2, kVelIdx0 + 2) =
    uncertainty.P_velocity();
  return 0.5 * (P + P.t());
}

std::string load_shipped_yaml()
{
#ifndef NAM_SOURCE_CONFIG_DIR
#error "NAM_SOURCE_CONFIG_DIR must be defined for config tests"
#endif
  const std::string path =
    std::string(NAM_SOURCE_CONFIG_DIR) + "/" + nam_params_yaml_filename();
  std::ifstream in(path);
  EXPECT_TRUE(in.good()) << path;
  std::ostringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

void expect_block_diagonal(const arma::mat & P)
{
  const int blocks[] = {kQuatIdx0, kOmegaIdx0, kPosIdx0, kVelIdx0};
  const int dims[] = {4, 3, 3, 3};
  for (int bi = 0; bi < 4; ++bi) {
    for (int bj = bi + 1; bj < 4; ++bj) {
      const int i0 = blocks[bi];
      const int j0 = blocks[bj];
      const int ni = dims[bi];
      const int nj = dims[bj];
      const arma::mat cross = P.submat(i0, j0, i0 + ni - 1, j0 + nj - 1);
      EXPECT_LT(arma::abs(cross).max(), kAbsTol);
    }
  }
}

}  // namespace

TEST(NamHistoricalNavigationInitialization, CompleteXyzAssembly)
{
  const Timestamp t0 = 42'000 * kMs;
  const arma::vec::fixed<4> q = nontrivial_q();
  const arma::vec::fixed<3> p = v3(10.5, -3.25, 7.75);
  const arma::vec::fixed<3> v = v3(1.2, -0.4, 0.9);
  const auto readiness = make_ready_xyz(t0, q, p, v);
  const auto uncertainty = distinct_uncertainty();

  NavigationState state;
  arma::mat P;
  Timestamp tout = 0;
  ASSERT_EQ(
    build_historical_navigation_initial_estimate(
      readiness, uncertainty, state, P, tout),
    HistoricalInitAssemblyStatus::Ok);
  EXPECT_EQ(tout, t0);

  arma::vec::fixed<4> qn;
  ASSERT_TRUE(quat_normalize(q, qn));
  EXPECT_LT(max_abs_vec(state.quaternion(), qn), 1e-12);
  EXPECT_LT(max_abs_vec(state.position_world(), p), 1e-12);
  EXPECT_LT(max_abs_vec(state.velocity_world(), v), 1e-12);
  EXPECT_LT(arma::norm(state.omega_body()), 1e-15);

  g_state_err = std::max(
    g_state_err,
    max_abs_vec(state.position_world(), p));
  std::cout << "NAM_A2A6B2B3A_XYZ_OMEGA_NORM=" << arma::norm(state.omega_body())
            << std::endl;
}

TEST(NamHistoricalNavigationInitialization, CompleteSplitAssembly)
{
  const Timestamp t0 = 18'500 * kMs;
  const arma::vec::fixed<4> q = nontrivial_q();
  const arma::vec::fixed<3> p = v3(-2.0, 4.5, 12.0);
  const arma::vec::fixed<3> v = v3(0.25, -1.1, 0.05);
  const auto uncertainty = distinct_uncertainty();

  const auto xyz = make_ready_xyz(t0, q, p, v);
  NavigationState s_xyz;
  arma::mat P_xyz;
  Timestamp t_xyz = 0;
  ASSERT_EQ(
    build_historical_navigation_initial_estimate(
      xyz, uncertainty, s_xyz, P_xyz, t_xyz),
    HistoricalInitAssemblyStatus::Ok);

  for (const bool preassemble : {true, false}) {
    const auto split = make_ready_split(t0, q, p, v, preassemble);
    NavigationState s_split;
    arma::mat P_split;
    Timestamp t_split = 0;
    ASSERT_EQ(
      build_historical_navigation_initial_estimate(
        split, uncertainty, s_split, P_split, t_split),
      HistoricalInitAssemblyStatus::Ok);
    EXPECT_EQ(t_split, t0);
    const double ds = max_abs_vec(s_split.x, s_xyz.x);
    const double dp = max_abs_mat(P_split, P_xyz);
    EXPECT_LT(ds, 1e-12);
    EXPECT_LT(dp, 1e-12);
    g_state_err = std::max(g_state_err, ds);
    g_cov_err = std::max(g_cov_err, dp);
    std::cout << "NAM_A2A6B2B3A_SPLIT_PREASM=" << preassemble
              << " STATE_ERR=" << ds << " COV_ERR=" << dp << std::endl;
  }
}

TEST(NamHistoricalNavigationInitialization, IncompleteRejected)
{
  const Timestamp t0 = 1000 * kMs;
  const auto q = nontrivial_q();
  const auto p = v3(1, 2, 3);
  const auto v = v3(0.1, 0.2, 0.3);
  const auto uncertainty = distinct_uncertainty();

  NavigationState scratch;
  arma::mat P_scratch;
  Timestamp t_scratch = 0;

  auto missing_att = make_ready_xyz(t0, q, p, v);
  missing_att.attitude.status = HistoricalAttitudeStatus::InsufficientSamples;
  EXPECT_EQ(
    build_historical_navigation_initial_estimate(
      missing_att, uncertainty, scratch, P_scratch, t_scratch),
    HistoricalInitAssemblyStatus::InvalidInput);

  auto bad_xyz = make_ready_xyz(t0, q, p, v);
  bad_xyz.position_xyz.status = HistoricalPositionStatus::InsufficientSamples;
  EXPECT_EQ(
    build_historical_navigation_initial_estimate(
      bad_xyz, uncertainty, scratch, P_scratch, t_scratch),
    HistoricalInitAssemblyStatus::IncompleteReadiness);

  auto incomplete_split = make_ready_split(t0, q, p, v, false);
  incomplete_split.split_position.vertical.status =
    HistoricalPositionStatus::InsufficientSamples;
  EXPECT_EQ(
    build_historical_navigation_initial_estimate(
      incomplete_split, uncertainty, scratch, P_scratch, t_scratch),
    HistoricalInitAssemblyStatus::IncompleteReadiness);

  auto not_ready = make_ready_xyz(t0, q, p, v);
  not_ready.status = HistoricalReadinessStatus::InsufficientHistory;
  EXPECT_EQ(
    build_historical_navigation_initial_estimate(
      not_ready, uncertainty, scratch, P_scratch, t_scratch),
    HistoricalInitAssemblyStatus::IncompleteReadiness);

  HistoricalNavigationInitialEstimate prefilled;
  prefilled.status = HistoricalInitAssemblyStatus::Ok;
  prefilled.t0 = 99 * kMs;
  prefilled.state.set_position_world(v3(8, 8, 8));
  prefilled.covariance.fill(3.0);
  const HistoricalNavigationInitialEstimate snapshot = prefilled;
  EXPECT_EQ(
    build_historical_navigation_initial_estimate(
      bad_xyz, uncertainty, prefilled),
    HistoricalInitAssemblyStatus::IncompleteReadiness);
  EXPECT_EQ(prefilled.t0, snapshot.t0);
  EXPECT_LT(max_abs_vec(prefilled.state.position_world(), snapshot.state.position_world()), 1e-15);
  EXPECT_LT(max_abs_mat(prefilled.covariance, snapshot.covariance), 1e-15);
}

TEST(NamHistoricalNavigationInitialization, CovarianceIndependentReference)
{
  const Timestamp t0 = 5000 * kMs;
  const auto readiness = make_ready_xyz(t0, nontrivial_q(), v3(1, -2, 3), v3(0.5, 0, -0.2));
  const auto uncertainty = distinct_uncertainty();

  NavigationState state;
  arma::mat P;
  Timestamp t0_out = 0;
  ASSERT_EQ(
    build_historical_navigation_initial_estimate(
      readiness, uncertainty, state, P, t0_out),
    HistoricalInitAssemblyStatus::Ok);

  arma::vec::fixed<4> qn;
  ASSERT_TRUE(quat_normalize(readiness.attitude.q_initial, qn));
  const arma::mat Pref = reference_covariance(qn, uncertainty);
  ASSERT_EQ(static_cast<int>(Pref.n_rows), kNavStateDim);

  g_cov_err = max_abs_mat(P, Pref);
  EXPECT_LT(g_cov_err, 1e-12);
  expect_block_diagonal(P);

  EXPECT_NEAR(P(kPosIdx0, kPosIdx0), uncertainty.sigma_pos_x * uncertainty.sigma_pos_x, 1e-14);
  EXPECT_NEAR(P(kVelIdx0 + 1, kVelIdx0 + 1), uncertainty.sigma_v * uncertainty.sigma_v, 1e-14);
  EXPECT_NEAR(
    P(kOmegaIdx0 + 2, kOmegaIdx0 + 2),
    uncertainty.sigma_omega * uncertainty.sigma_omega, 1e-14);

  std::cout << "NAM_A2A6B2B3A_COV_REF_ERR=" << g_cov_err << std::endl;
}

TEST(NamHistoricalNavigationInitialization, QuatCovProperties)
{
  const Timestamp t0 = 9000 * kMs;
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_normalize(nontrivial_q(), q));
  const auto readiness = make_ready_xyz(t0, q, v3(0, 0, 0), v3(0, 0, 0));
  const auto uncertainty = distinct_uncertainty();

  NavigationState state;
  arma::mat P;
  Timestamp t0_out = 0;
  ASSERT_EQ(
    build_historical_navigation_initial_estimate(
      readiness, uncertainty, state, P, t0_out),
    HistoricalInitAssemblyStatus::Ok);

  const arma::mat Pqq = P.submat(kQuatIdx0, kQuatIdx0, kQuatIdx0 + 3, kQuatIdx0 + 3);
  EXPECT_LT(std::abs(arma::norm(state.quaternion()) - 1.0), kUnitQuatTol);
  EXPECT_LT(arma::abs(Pqq - Pqq.t()).max(), kCovSymmetryTol);
  EXPECT_GE(min_eig(Pqq), -1e-12);
  EXPECT_EQ(numerical_rank(Pqq), 3);
  EXPECT_LT(std::abs(arma::as_scalar(q.t() * Pqq * q)), 1e-12);

  arma::vec::fixed<4> qneg = -q;
  arma::mat::fixed<4, 4> Pqq_neg_ref;
  ASSERT_TRUE(
    construct_initial_quaternion_covariance(qneg, uncertainty.R_theta(), Pqq_neg_ref));
  const double sign_err = max_abs_mat(Pqq, Pqq_neg_ref);
  EXPECT_LT(sign_err, 1e-12);
  std::cout << "NAM_A2A6B2B3A_QUAT_RADIAL="
            << std::abs(arma::as_scalar(q.t() * Pqq * q))
            << " SIGN_FLIP_ERR=" << sign_err << std::endl;
}

TEST(NamHistoricalNavigationInitialization, NoSampleCountReduction)
{
  const Timestamp t0 = 11'000 * kMs;
  const auto q = nontrivial_q();
  const auto p = v3(4, 5, 6);
  const auto v = v3(-1, 0.2, 0.3);
  const auto uncertainty = distinct_uncertainty();

  auto base = make_ready_xyz(t0, q, p, v);
  base.attitude.n_used = 12;
  base.attitude.residual_rms_rad = 0.01;
  base.position_xyz.n_used = 20;
  base.position_xyz.residual_rms_m = 0.05;

  auto variant = base;
  variant.attitude.n_used = 3;
  variant.attitude.residual_rms_rad = 0.9;
  variant.position_xyz.n_used = 4;
  variant.position_xyz.residual_rms_m = 2.5;

  NavigationState s0, s1;
  arma::mat P0, P1;
  Timestamp t0_out = 0, t1_out = 0;
  ASSERT_EQ(
    build_historical_navigation_initial_estimate(
      base, uncertainty, s0, P0, t0_out),
    HistoricalInitAssemblyStatus::Ok);
  ASSERT_EQ(
    build_historical_navigation_initial_estimate(
      variant, uncertainty, s1, P1, t1_out),
    HistoricalInitAssemblyStatus::Ok);

  const double ds = max_abs_vec(s0.x, s1.x);
  const double dp = max_abs_mat(P0, P1);
  EXPECT_LT(ds, 1e-15);
  EXPECT_LT(dp, 1e-15);
  std::cout << "NAM_A2A6B2B3A_SAMPLE_COUNT_STATE_ERR=" << ds
            << " COV_ERR=" << dp << std::endl;
}

TEST(NamHistoricalNavigationInitialization, ConfigConsumption)
{
  NamConfig cfg = NamConfig::ShippedDefaults();
  EXPECT_TRUE(cfg.historical_uncertainty.is_valid());
  auto u_shipped = cfg.historical_initialization_uncertainty_config();
  EXPECT_TRUE(u_shipped.is_valid());

  cfg.historical_uncertainty.Sigma_init_pos_historical_z = 9.5;
  auto u_modified = cfg.historical_initialization_uncertainty_config();
  EXPECT_NE(u_modified.sigma_pos_z, u_shipped.sigma_pos_z);

  const Timestamp t0 = 7000 * kMs;
  const auto readiness = make_ready_xyz(t0, nontrivial_q(), v3(1, 1, 1), v3(0, 0, 0));

  NavigationState s0, s1;
  arma::mat P0, P1;
  Timestamp tout = 0;
  ASSERT_EQ(
    build_historical_navigation_initial_estimate(
      readiness, u_shipped, s0, P0, tout),
    HistoricalInitAssemblyStatus::Ok);
  ASSERT_EQ(
    build_historical_navigation_initial_estimate(
      readiness, u_modified, s1, P1, tout),
    HistoricalInitAssemblyStatus::Ok);
  EXPECT_NEAR(
    P0(kPosIdx0 + 2, kPosIdx0 + 2),
    u_shipped.sigma_pos_z * u_shipped.sigma_pos_z, 1e-12);
  EXPECT_NEAR(
    P1(kPosIdx0 + 2, kPosIdx0 + 2),
    u_modified.sigma_pos_z * u_modified.sigma_pos_z, 1e-12);
  EXPECT_GT(P1(kPosIdx0 + 2, kPosIdx0 + 2), P0(kPosIdx0 + 2, kPosIdx0 + 2));

  HistoricalInitializationUncertaintyConfig bad;
  bad.sigma_v = -1.0;
  EXPECT_FALSE(bad.is_valid());
  NavigationState scratch;
  arma::mat P_scratch;
  Timestamp t_scratch = 0;
  EXPECT_EQ(
    build_historical_navigation_initial_estimate(
      readiness, bad, scratch, P_scratch, t_scratch),
    HistoricalInitAssemblyStatus::InvalidInput);

  const std::string yaml = load_shipped_yaml();
  EXPECT_TRUE(nam_params_yaml_contains_required_keys(yaml));
  std::cout << "NAM_A2A6B2B3A_CONFIG_PZ_SHIPPED="
            << P0(kPosIdx0 + 2, kPosIdx0 + 2)
            << " PZ_MOD=" << P1(kPosIdx0 + 2, kPosIdx0 + 2) << std::endl;
}

TEST(NamHistoricalNavigationInitialization, FilterCommitment)
{
  const Timestamp t0 = 20'000 * kMs;
  const auto readiness = make_ready_xyz(
    t0, nontrivial_q(), v3(3, -1, 2), v3(0.7, 0.1, -0.2));
  const auto uncertainty = distinct_uncertainty();

  NavigationState cand;
  arma::mat Pcand;
  Timestamp tcand = 0;
  ASSERT_EQ(
    build_historical_navigation_initial_estimate(
      readiness, uncertainty, cand, Pcand, tcand),
    HistoricalInitAssemblyStatus::Ok);

  NavigationFilter filt;
  Timestamp tcommit = 0;
  ASSERT_EQ(
    initialize_navigation_from_historical_estimate(
      filt, readiness, uncertainty, tcommit),
    HistoricalInitAssemblyStatus::Ok);
  EXPECT_TRUE(filt.is_initialized());
  EXPECT_EQ(tcommit, t0);
  g_state_err = max_abs_vec(filt.state().x, cand.x);
  g_cov_err = max_abs_mat(filt.covariance(), Pcand);
  EXPECT_LT(g_state_err, 1e-10);
  EXPECT_LT(g_cov_err, 1e-10);

  NavigationFilter untouched;
  auto bad = readiness;
  bad.position_xyz.status = HistoricalPositionStatus::InsufficientSamples;
  EXPECT_EQ(
    initialize_navigation_from_historical_estimate(
      untouched, bad, uncertainty, tcommit),
    HistoricalInitAssemblyStatus::IncompleteReadiness);
  EXPECT_FALSE(untouched.is_initialized());

  std::cout << "NAM_A2A6B2B3A_FILTER_STATE_ERR=" << g_state_err
            << " COV_ERR=" << g_cov_err << std::endl;
}

TEST(NamHistoricalNavigationInitialization, VelocityAidingIndependence)
{
  const Timestamp t0 = 30'000 * kMs;
  const arma::vec::fixed<3> v_hist = v3(3.3, -2.2, 1.1);
  const auto readiness = make_ready_xyz(t0, nontrivial_q(), v3(0, 0, 10), v_hist);
  const auto uncertainty = distinct_uncertainty();

  NavigationState state;
  arma::mat P;
  Timestamp tout = 0;
  ASSERT_EQ(
    build_historical_navigation_initial_estimate(
      readiness, uncertainty, state, P, tout),
    HistoricalInitAssemblyStatus::Ok);
  EXPECT_LT(max_abs_vec(state.velocity_world(), v_hist), 1e-12);

  NamConfig cfg = NamConfig::ShippedDefaults();
  EXPECT_FALSE(cfg.measurements.Velocity_aiding_enable);
  cfg.measurements.Velocity_aiding_enable = true;
  EXPECT_TRUE(cfg.historical_collector_config().velocity_aiding_enable);
  // Assembly path does not consume NamConfig or velocity aiding; same v_W.
  NavigationState state2;
  ASSERT_EQ(
    build_historical_navigation_initial_estimate(
      readiness, uncertainty, state2, P, tout),
    HistoricalInitAssemblyStatus::Ok);
  const double dv = max_abs_vec(state.velocity_world(), state2.velocity_world());
  EXPECT_LT(dv, 1e-15);
  std::cout << "NAM_A2A6B2B3A_V_AIDING_DV=" << dv
            << " V_NORM=" << arma::norm(state.velocity_world()) << std::endl;
}