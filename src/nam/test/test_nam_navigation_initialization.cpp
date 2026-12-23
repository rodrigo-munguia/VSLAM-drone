/**
 * NAM-A2a.6a: navigation initialization from external measurements.
 */

#include <cmath>
#include <iostream>
#include <limits>
#include <random>

#include <gtest/gtest.h>

#include "navigation_filter.hpp"
#include "navigation_initialization.hpp"
#include "quaternion_math.hpp"

using nam::AccelerationNoiseConfig;
using nam::InitializationReadiness;
using nam::MotionModelConfig;
using nam::NavigationFilter;
using nam::NavigationInitializationConfig;
using nam::NavigationInitializationMeasurements;
using nam::NavigationState;
using nam::PositionInitializationPath;
using nam::build_navigation_initial_estimate;
using nam::construct_initial_quaternion_covariance;
using nam::evaluate_initialization_readiness;
using nam::initialize_navigation_from_measurements;
using nam::kNavStateDim;
using nam::kOmegaIdx0;
using nam::kPosIdx0;
using nam::kQuatIdx0;
using nam::kUnitQuatTol;
using nam::kVelIdx0;
using nam::quat_align_sign;
using nam::quat_conjugate;
using nam::quat_exp_map;
using nam::quat_identity;
using nam::quat_left_multiply_matrix;
using nam::quat_multiply;
using nam::quat_normalize;
using nam::quaternion_right_perturbation_jacobian;

namespace
{

constexpr double kAbsTol = 1e-11;
constexpr double kFdAbsTol = 5e-8;
constexpr double kFdEps = 1e-7;

double g_max_B_fd = 0.0;
double g_max_Pqq = 0.0;
double g_max_commit = 0.0;
double g_max_q_norm = 0.0;
double g_max_radial = 0.0;
double g_min_eig = 1e300;
double g_mc_rel = 0.0;
double g_dup_neg = 0.0;

// Moving init experiments
double g_mv_init_pos = 0, g_mv_final_pos = 0;
double g_mv_init_vel = 0, g_mv_final_vel = 0;
double g_mv_init_att = 0, g_mv_final_att = 0;
double g_mv_init_w = 0, g_mv_final_w = 0;
double g_uv_init_pos = 0, g_uv_final_pos = 0;
double g_uv_init_vel = 0, g_uv_final_vel = 0;
double g_uv_init_att = 0, g_uv_final_att = 0;
double g_uv_init_w = 0, g_uv_final_w = 0;

arma::vec::fixed<3> v3(double a, double b, double c)
{
  return arma::vec::fixed<3>({a, b, c});
}

arma::vec::fixed<4> q4(double w, double x, double y, double z)
{
  return arma::vec::fixed<4>({w, x, y, z});
}

arma::vec::fixed<2> v2(double a, double b)
{
  return arma::vec::fixed<2>({a, b});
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

double attitude_error_rad(
  const arma::vec::fixed<4> & q_est, const arma::vec::fixed<4> & q_true)
{
  arma::vec::fixed<4> qe, qt;
  if (!quat_normalize(q_est, qe) || !quat_normalize(q_true, qt)) {
    return NAN;
  }
  const arma::vec::fixed<4> qa = quat_align_sign(qe, qt);
  const arma::vec::fixed<4> qr = quat_multiply(quat_conjugate(qt), qa);
  return 2.0 * std::acos(std::min(1.0, std::abs(qr(0))));
}

NavigationInitializationConfig valid_config()
{
  return NavigationInitializationConfig::FromIsotropicStddevs(0.5, 2.0);
}

arma::mat::fixed<3, 3> eye3_scaled(double s)
{
  arma::mat::fixed<3, 3> M;
  M.eye();
  M *= s;
  return M;
}

void track(const NavigationState & s, const arma::mat & P)
{
  g_max_q_norm =
    std::max(g_max_q_norm, std::abs(arma::norm(s.quaternion()) - 1.0));
  g_max_radial = std::max(
    g_max_radial,
    std::abs(arma::as_scalar(
      s.quaternion().t() * P.submat(0, 0, 3, 3) * s.quaternion())));
  g_min_eig = std::min(g_min_eig, min_eig(P));
}

}  // namespace

TEST(NamInitReadiness, MissingAndAmbiguousRejected)
{
  const auto cfg = valid_config();
  NavigationInitializationMeasurements m;
  EXPECT_EQ(
    evaluate_initialization_readiness(m, cfg),
    InitializationReadiness::MissingRequired);

  m.set_attitude(quat_identity(), eye3_scaled(0.01));
  EXPECT_EQ(
    evaluate_initialization_readiness(m, cfg),
    InitializationReadiness::MissingRequired);

  arma::mat::fixed<2, 2> Rxy0;
  Rxy0.eye();
  Rxy0 *= 0.1;

  // XY without altitude variance (default 0) → invalid once path set
  m.set_position_xy_altitude(v2(1, 2), Rxy0, 5.0, 0.0);
  EXPECT_EQ(
    evaluate_initialization_readiness(m, cfg),
    InitializationReadiness::InvalidInput);

  // Complete XY+alt ready; velocity not required
  m.set_position_xy_altitude(v2(1, 2), Rxy0, 5.0, 0.25);
  EXPECT_EQ(
    evaluate_initialization_readiness(m, cfg), InitializationReadiness::Ready);

  // Default config invalid
  EXPECT_EQ(
    evaluate_initialization_readiness(m, NavigationInitializationConfig{}),
    InitializationReadiness::InvalidInput);

  // Invalid supplied velocity ≠ absent
  m.set_velocity_world(v3(1, 0, 0), arma::mat::fixed<3, 3>(arma::fill::zeros));
  EXPECT_EQ(
    evaluate_initialization_readiness(m, cfg),
    InitializationReadiness::InvalidInput);
  m.clear_velocity();
  EXPECT_EQ(
    evaluate_initialization_readiness(m, cfg), InitializationReadiness::Ready);
}

TEST(NamInitConstruction, XyzAndXyAltitude)
{
  const auto cfg = valid_config();
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_normalize(q4(0.6, 0.2, -0.3, 0.4), q));
  arma::mat::fixed<3, 3> Rth = eye3_scaled(0.02);
  Rth(0, 1) = Rth(1, 0) = 0.001;

  arma::mat::fixed<3, 3> Rp;
  Rp.eye();
  Rp(0, 0) = 0.4;
  Rp(1, 1) = 0.5;
  Rp(2, 2) = 0.9;
  Rp(0, 2) = Rp(2, 0) = 0.05;

  NavigationInitializationMeasurements mxyz;
  mxyz.set_attitude(q, Rth);
  mxyz.set_position_xyz(v3(10, -20, 35), Rp);

  NavigationState st;
  arma::mat P;
  ASSERT_EQ(
    build_navigation_initial_estimate(mxyz, cfg, st, P),
    InitializationReadiness::Ready);
  EXPECT_LT(max_abs_vec(st.quaternion(), q), 1e-14);
  EXPECT_LT(max_abs_vec(st.position_world(), v3(10, -20, 35)), 1e-15);
  EXPECT_LT(arma::norm(st.omega_body()), 1e-15);
  EXPECT_LT(arma::norm(st.velocity_world()), 1e-15);
  EXPECT_LT(
    max_abs_mat(P.submat(kPosIdx0, kPosIdx0, kPosIdx0 + 2, kPosIdx0 + 2), Rp),
    1e-14);
  EXPECT_NEAR(P(kPosIdx0, kPosIdx0 + 2), 0.05, 1e-14);

  // XY + altitude independence
  arma::mat::fixed<2, 2> Rxy;
  Rxy(0, 0) = 0.2;
  Rxy(1, 1) = 0.3;
  Rxy(0, 1) = Rxy(1, 0) = 0.05;
  NavigationInitializationMeasurements mxy;
  mxy.set_attitude(q, Rth);
  mxy.set_position_xy_altitude(v2(3, 4), Rxy, 12.5, 0.7);
  NavigationState st2;
  arma::mat P2;
  ASSERT_EQ(
    build_navigation_initial_estimate(mxy, cfg, st2, P2),
    InitializationReadiness::Ready);
  EXPECT_LT(max_abs_vec(st2.position_world(), v3(3, 4, 12.5)), 1e-15);
  EXPECT_NEAR(P2(kPosIdx0 + 2, kPosIdx0 + 2), 0.7, 0.0);
  EXPECT_NEAR(P2(kPosIdx0, kPosIdx0 + 2), 0.0, 0.0);
  EXPECT_NEAR(P2(kPosIdx0 + 1, kPosIdx0 + 2), 0.0, 0.0);
  EXPECT_NEAR(P2(kPosIdx0, kPosIdx0 + 1), 0.05, 1e-14);
}

TEST(NamInitConstruction, WorldFramePreservationAndVelocity)
{
  const auto cfg = valid_config();
  // Substantial yaw + roll/pitch, nonzero position/alt
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_exp_map(v3(0.2, -0.15, 1.7), q));
  const arma::vec::fixed<3> p = v3(100.5, -50.25, 42.0);

  NavigationInitializationMeasurements m;
  m.set_attitude(q, eye3_scaled(0.01));
  m.set_position_xyz(p, eye3_scaled(0.1));
  m.set_velocity_world(v3(3.0, -1.5, 0.25), eye3_scaled(0.05));

  NavigationState st;
  arma::mat P;
  ASSERT_EQ(
    build_navigation_initial_estimate(m, cfg, st, P),
    InitializationReadiness::Ready);
  EXPECT_LT(attitude_error_rad(st.quaternion(), q), 1e-14);
  EXPECT_LT(max_abs_vec(st.position_world(), p), 1e-15);
  // No yaw/alt/origin reset
  EXPECT_GT(std::abs(st.position_world()(0)), 1.0);
  EXPECT_GT(std::abs(st.position_world()(2)), 1.0);
  EXPECT_LT(max_abs_vec(st.velocity_world(), v3(3.0, -1.5, 0.25)), 1e-15);
  // Velocity not rotated by attitude
  EXPECT_NEAR(st.velocity_world()(0), 3.0, 0.0);

  arma::mat::fixed<3, 3> Rv;
  Rv.eye();
  Rv(0, 1) = Rv(1, 0) = 0.01;
  Rv(0, 0) = 0.08;
  Rv(1, 1) = 0.09;
  Rv(2, 2) = 0.04;
  m.set_velocity_world(v3(1, 2, 3), Rv);
  ASSERT_EQ(
    build_navigation_initial_estimate(m, cfg, st, P),
    InitializationReadiness::Ready);
  EXPECT_LT(
    max_abs_mat(P.submat(kVelIdx0, kVelIdx0, kVelIdx0 + 2, kVelIdx0 + 2), Rv),
    1e-14);

  // Unobserved velocity
  m.clear_velocity();
  ASSERT_EQ(
    build_navigation_initial_estimate(m, cfg, st, P),
    InitializationReadiness::Ready);
  EXPECT_LT(arma::norm(st.velocity_world()), 1e-15);
  EXPECT_LT(
    max_abs_mat(
      P.submat(kVelIdx0, kVelIdx0, kVelIdx0 + 2, kVelIdx0 + 2),
      cfg.unobserved_linear_velocity_covariance),
    1e-14);

  // Unobserved omega
  EXPECT_LT(arma::norm(st.omega_body()), 1e-15);
  EXPECT_LT(
    max_abs_mat(
      P.submat(kOmegaIdx0, kOmegaIdx0, kOmegaIdx0 + 2, kOmegaIdx0 + 2),
      cfg.initial_angular_velocity_covariance),
    1e-14);
}

TEST(NamInitQuatCov, DerivativeFdAndKnownAnswer)
{
  // Identity: P_qq = diag(0, 0.25 R)
  arma::mat::fixed<3, 3> R = eye3_scaled(0.04);
  R(1, 1) = 0.16;
  R(2, 2) = 0.09;
  arma::mat::fixed<4, 4> Pqq;
  ASSERT_TRUE(
    construct_initial_quaternion_covariance(quat_identity(), R, Pqq));
  arma::mat::fixed<4, 4> Pref;
  Pref.zeros();
  Pref.submat(1, 1, 3, 3) = 0.25 * R;
  EXPECT_LT(max_abs_mat(Pqq, Pref), 1e-14);

  auto check_B = [&](const arma::vec::fixed<4> & q0) {
    arma::mat::fixed<4, 3> B;
    ASSERT_TRUE(quaternion_right_perturbation_jacobian(q0, B));
    arma::mat::fixed<4, 3> B_fd;
    B_fd.zeros();
    for (int j = 0; j < 3; ++j) {
      arma::vec::fixed<3> ep, em;
      ep.zeros();
      em.zeros();
      ep(j) = kFdEps;
      em(j) = -kFdEps;
      arma::vec::fixed<4> qp, qm, dp, dm;
      ASSERT_TRUE(quat_exp_map(ep, dp));
      ASSERT_TRUE(quat_exp_map(em, dm));
      qp = quat_multiply(q0, dp);
      qm = quat_multiply(q0, dm);
      B_fd.col(j) = (qp - qm) / (2.0 * kFdEps);
    }
    const double err = max_abs_mat(B, B_fd);
    g_max_B_fd = std::max(g_max_B_fd, err);
    EXPECT_LT(err, kFdAbsTol);
  };

  check_B(quat_identity());
  arma::vec::fixed<4> qn;
  ASSERT_TRUE(quat_normalize(q4(0.5, 0.3, -0.2, 0.4), qn));
  check_B(qn);
  check_B(-qn);

  arma::arma_rng::set_seed(17);
  for (int i = 0; i < 5; ++i) {
    arma::vec::fixed<3> phi = arma::randn<arma::vec>(3) * 0.4;
    arma::vec::fixed<4> qr;
    ASSERT_TRUE(quat_exp_map(arma::vec::fixed<3>(phi), qr));
    check_B(qr);
  }

  // Correlated R_theta at nontrivial attitude
  arma::mat::fixed<3, 3> Rc;
  Rc.eye();
  Rc *= 0.01;
  Rc(0, 2) = Rc(2, 0) = 0.002;
  Rc(1, 1) = 0.04;
  ASSERT_TRUE(construct_initial_quaternion_covariance(qn, Rc, Pqq));
  arma::mat::fixed<4, 3> B;
  ASSERT_TRUE(quaternion_right_perturbation_jacobian(qn, B));
  const arma::mat::fixed<4, 4> Pref2 = B * Rc * B.t();
  g_max_Pqq = max_abs_mat(Pqq, Pref2);
  EXPECT_LT(g_max_Pqq, 1e-14);
  EXPECT_EQ(numerical_rank(Pqq), 3);
  EXPECT_LT(std::abs(arma::as_scalar(qn.t() * Pqq * qn)), 1e-12);
  EXPECT_GT(min_eig(Pqq), -1e-14);
}

TEST(NamInitQuatCov, MonteCarlo)
{
  constexpr unsigned kSeed = 123;
  constexpr int kN = 5000;
  arma::vec::fixed<4> q0;
  ASSERT_TRUE(quat_normalize(q4(0.7, 0.1, 0.2, -0.3), q0));
  arma::mat::fixed<3, 3> R;
  R.zeros();
  R(0, 0) = 1e-4;
  R(1, 1) = 4e-4;
  R(2, 2) = 2.25e-4;
  R(0, 1) = R(1, 0) = 2e-5;

  arma::mat::fixed<4, 4> Pqq;
  ASSERT_TRUE(construct_initial_quaternion_covariance(q0, R, Pqq));

  arma::mat L;
  ASSERT_TRUE(arma::chol(L, R, "lower"));
  std::mt19937 rng(kSeed);
  std::normal_distribution<double> n01(0.0, 1.0);

  arma::mat::fixed<4, 4> emp;
  emp.zeros();
  arma::vec::fixed<4> mean;
  mean.zeros();
  for (int i = 0; i < kN; ++i) {
    arma::vec::fixed<3> z;
    z(0) = n01(rng);
    z(1) = n01(rng);
    z(2) = n01(rng);
    arma::vec::fixed<4> dq, qs;
    ASSERT_TRUE(quat_exp_map(arma::vec::fixed<3>(L * z), dq));
    qs = quat_multiply(q0, dq);
    qs = quat_align_sign(qs, q0);
    mean += qs;
    emp += qs * qs.t();
  }
  mean /= static_cast<double>(kN);
  emp = emp / static_cast<double>(kN) - mean * mean.t();
  g_mc_rel = max_abs_mat(emp, Pqq) / std::max(1e-12, arma::abs(Pqq).max());
  EXPECT_LT(g_mc_rel, 0.12);
}

TEST(NamInitCovariance, BlockDiagonalAndSignEquivalence)
{
  const auto cfg = valid_config();
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_normalize(q4(0.55, 0.25, -0.15, 0.35), q));
  arma::mat::fixed<3, 3> Rth = eye3_scaled(0.03);
  Rth(0, 1) = Rth(1, 0) = 0.005;

  NavigationInitializationMeasurements mp, mn;
  mp.set_attitude(q, Rth);
  mn.set_attitude(-q, Rth);
  mp.set_position_xyz(v3(1, 2, 3), eye3_scaled(0.2));
  mn.set_position_xyz(v3(1, 2, 3), eye3_scaled(0.2));
  mp.set_velocity_world(v3(0.5, -0.2, 0.1), eye3_scaled(0.08));
  mn.set_velocity_world(v3(0.5, -0.2, 0.1), eye3_scaled(0.08));

  NavigationState sp, sn;
  arma::mat Pp, Pn;
  ASSERT_EQ(
    build_navigation_initial_estimate(mp, cfg, sp, Pp),
    InitializationReadiness::Ready);
  ASSERT_EQ(
    build_navigation_initial_estimate(mn, cfg, sn, Pn),
    InitializationReadiness::Ready);

  EXPECT_LT(attitude_error_rad(sp.quaternion(), sn.quaternion()), 1e-14);
  EXPECT_LT(max_abs_vec(sp.x.subvec(4, 12), sn.x.subvec(4, 12)), 1e-14);

  arma::mat D = arma::eye(kNavStateDim, kNavStateDim);
  D.submat(0, 0, 3, 3) = -arma::eye(4, 4);
  EXPECT_LT(max_abs_mat(Pn, D * Pp * D.t()), 1e-12);

  // Cross-blocks zero
  EXPECT_LT(arma::abs(Pp.submat(0, 4, 3, 12)).max(), 1e-15);
  EXPECT_LT(arma::abs(Pp.submat(4, 0, 6, 3)).max(), 1e-15);
  EXPECT_LT(arma::abs(Pp.submat(4, 7, 6, 12)).max(), 1e-15);
  EXPECT_EQ(Pp.n_rows, 13u);
  EXPECT_GT(min_eig(Pp), -1e-12);
  track(sp, Pp);
}

TEST(NamInitFilter, CommitNoDuplicateFusion)
{
  const auto cfg = valid_config();
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_normalize(q4(0.8, 0.1, -0.2, 0.3), q));
  arma::mat::fixed<3, 3> Rth = eye3_scaled(0.02);
  arma::mat::fixed<3, 3> Rp = eye3_scaled(0.25);

  NavigationInitializationMeasurements m;
  m.set_attitude(q, Rth);
  m.set_position_xyz(v3(5, -3, 8), Rp);

  NavigationState cand;
  arma::mat Pcand;
  ASSERT_EQ(
    build_navigation_initial_estimate(m, cfg, cand, Pcand),
    InitializationReadiness::Ready);

  NavigationFilter filt;
  ASSERT_EQ(
    initialize_navigation_from_measurements(filt, m, cfg),
    InitializationReadiness::Ready);
  EXPECT_TRUE(filt.is_initialized());
  EXPECT_LT(max_abs_vec(filt.state().x, cand.x), 1e-12);
  g_max_commit = max_abs_mat(filt.covariance(), Pcand);
  // Existing initialize() may apply J_norm; already-consistent candidate ≈ same
  EXPECT_LT(g_max_commit, 1e-10);
  EXPECT_LT(std::abs(arma::norm(filt.state().quaternion()) - 1.0), kUnitQuatTol);

  // Negative control: fusing position again would shrink P_pp
  NavigationFilter f2;
  ASSERT_TRUE(f2.initialize(cand, Pcand));
  const double pz_before = f2.covariance()(kPosIdx0 + 2, kPosIdx0 + 2);
  ASSERT_EQ(
    f2.update_position_xyz(v3(5, -3, 8), Rp).status,
    nam::MeasurementUpdateStatus::Accepted);
  const double pz_after = f2.covariance()(kPosIdx0 + 2, kPosIdx0 + 2);
  g_dup_neg = pz_before - pz_after;
  EXPECT_GT(g_dup_neg, 1e-3);
  // Actual init retained single-use uncertainty (≈ candidate)
  EXPECT_NEAR(
    filt.covariance()(kPosIdx0 + 2, kPosIdx0 + 2),
    Pcand(kPosIdx0 + 2, kPosIdx0 + 2), 1e-9);
  track(filt.state(), filt.covariance());
}

TEST(NamInitFilter, AtomicFailureAndReinit)
{
  NavigationFilter filt;
  NavigationState dummy;
  arma::mat Pdummy = arma::eye(kNavStateDim, kNavStateDim);
  // Failed build leaves outputs unchanged
  arma::mat P_sentinel = arma::ones(2, 2);
  NavigationState s_sentinel;
  s_sentinel.x.fill(42.0);
  NavigationInitializationMeasurements bad;
  EXPECT_EQ(
    build_navigation_initial_estimate(
      bad, valid_config(), s_sentinel, P_sentinel),
    InitializationReadiness::MissingRequired);
  EXPECT_NEAR(s_sentinel.x(0), 42.0, 0.0);
  EXPECT_EQ(P_sentinel.n_rows, 2u);

  EXPECT_EQ(
    initialize_navigation_from_measurements(filt, bad, valid_config()),
    InitializationReadiness::MissingRequired);
  EXPECT_FALSE(filt.is_initialized());

  // Valid init then failed reinit preserves state
  NavigationInitializationMeasurements good;
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_normalize(q4(0.9, 0.1, 0.1, 0.1), q));
  good.set_attitude(q, eye3_scaled(0.01));
  good.set_position_xyz(v3(1, 2, 3), eye3_scaled(0.1));
  ASSERT_EQ(
    initialize_navigation_from_measurements(filt, good, valid_config()),
    InitializationReadiness::Ready);
  const auto x0 = filt.state().x;
  const auto P0 = filt.covariance();

  NavigationInitializationMeasurements bad_vel = good;
  bad_vel.set_velocity_world(v3(1, 0, 0), arma::mat::fixed<3, 3>(arma::fill::zeros));
  EXPECT_EQ(
    initialize_navigation_from_measurements(filt, bad_vel, valid_config()),
    InitializationReadiness::InvalidInput);
  EXPECT_TRUE(filt.is_initialized());
  EXPECT_LT(max_abs_vec(filt.state().x, x0), 1e-15);
  EXPECT_LT(max_abs_mat(filt.covariance(), P0), 1e-15);
  (void)dummy;
  (void)Pdummy;
}

TEST(NamInitMoving, MeasuredAndUnobservedVelocity)
{
  MotionModelConfig motion;
  AccelerationNoiseConfig noise;
  noise.sigma_alpha = 0.05;
  noise.sigma_accel = 0.1;
  const auto cfg =
    NavigationInitializationConfig::FromIsotropicStddevs(0.8, 3.0);

  auto run = [&](bool with_vel, double & ip, double & fp, double & iv,
                 double & fv, double & ia, double & fa, double & iw,
                 double & fw) {
    const double dt = 0.1;
    arma::vec::fixed<4> q_true = quat_identity();
    arma::vec::fixed<3> p_true = v3(0, 0, 20);
    arma::vec::fixed<3> v_true = v3(2.0, 0.5, 0.0);
    arma::vec::fixed<3> w_true = v3(0.0, 0.1, 0.3);

    arma::vec::fixed<4> q_err;
    ASSERT_TRUE(quat_exp_map(v3(0.08, -0.05, 0.04), q_err));
    const arma::vec::fixed<4> q_nav = quat_multiply(q_true, q_err);

    NavigationInitializationMeasurements m;
    m.set_attitude(q_nav, eye3_scaled(0.01));
    m.set_position_xyz(p_true + v3(0.5, -0.4, 0.3), eye3_scaled(0.5));
    if (with_vel) {
      m.set_velocity_world(v_true + v3(0.2, -0.1, 0.05), eye3_scaled(0.2));
    }

    NavigationFilter filt(motion, noise);
    ASSERT_EQ(
      initialize_navigation_from_measurements(filt, m, cfg),
      InitializationReadiness::Ready);

    ip = arma::norm(filt.state().position_world() - p_true);
    iv = arma::norm(filt.state().velocity_world() - v_true);
    ia = attitude_error_rad(filt.state().quaternion(), q_true);
    iw = arma::norm(filt.state().omega_body() - w_true);  // omega starts at 0
    EXPECT_GT(ia, 1e-3);

    arma::mat::fixed<2, 2> Rxy;
    Rxy.eye();
    Rxy *= 0.05;
    arma::mat::fixed<3, 3> Ratt = eye3_scaled(0.001);
    arma::mat::fixed<3, 3> Rv = eye3_scaled(0.05);
    std::mt19937 rng(with_vel ? 7u : 11u);
    std::normal_distribution<double> n01(0.0, 1.0);

    for (int k = 0; k < 25; ++k) {
      arma::vec::fixed<4> dq;
      ASSERT_TRUE(quat_exp_map(dt * w_true, dq));
      q_true = quat_multiply(q_true, dq);
      arma::vec::fixed<4> qn;
      ASSERT_TRUE(quat_normalize(q_true, qn));
      q_true = qn;
      p_true += dt * v_true;

      ASSERT_TRUE(filt.predict(dt));
      ASSERT_EQ(
        filt
          .update_position_xy(
            arma::vec::fixed<2>(
              {p_true(0) + 0.05 * n01(rng), p_true(1) + 0.05 * n01(rng)}),
            Rxy)
          .status,
        nam::MeasurementUpdateStatus::Accepted);
      ASSERT_EQ(
        filt.update_altitude(p_true(2) + 0.05 * n01(rng), 0.05).status,
        nam::MeasurementUpdateStatus::Accepted);
      ASSERT_EQ(filt.update_attitude(q_true, Ratt).status,
        nam::MeasurementUpdateStatus::Accepted);
      if (k % 2 == 0) {
        ASSERT_EQ(
          filt
            .update_velocity_world(
              v_true + v3(0.02 * n01(rng), 0.02 * n01(rng), 0.02 * n01(rng)),
              Rv)
            .status,
          nam::MeasurementUpdateStatus::Accepted);
      }
    }

    fp = arma::norm(filt.state().position_world() - p_true);
    fv = arma::norm(filt.state().velocity_world() - v_true);
    fa = attitude_error_rad(filt.state().quaternion(), q_true);
    fw = arma::norm(filt.state().omega_body() - w_true);
    EXPECT_LT(fp, ip);
    EXPECT_LT(fa, ia);
    EXPECT_LT(fw, iw);
    if (!with_vel) {
      EXPECT_LT(fv, iv);
    }
    EXPECT_LT(std::abs(arma::norm(filt.state().quaternion()) - 1.0), kUnitQuatTol);
    track(filt.state(), filt.covariance());
  };

  run(true, g_mv_init_pos, g_mv_final_pos, g_mv_init_vel, g_mv_final_vel,
    g_mv_init_att, g_mv_final_att, g_mv_init_w, g_mv_final_w);
  run(false, g_uv_init_pos, g_uv_final_pos, g_uv_init_vel, g_uv_final_vel,
    g_uv_init_att, g_uv_final_att, g_uv_init_w, g_uv_final_w);

  std::cout << "NAM_A2A6A_MV_INIT_POS=" << g_mv_init_pos << std::endl;
  std::cout << "NAM_A2A6A_MV_FINAL_POS=" << g_mv_final_pos << std::endl;
  std::cout << "NAM_A2A6A_MV_INIT_VEL=" << g_mv_init_vel << std::endl;
  std::cout << "NAM_A2A6A_MV_FINAL_VEL=" << g_mv_final_vel << std::endl;
  std::cout << "NAM_A2A6A_MV_INIT_ATT=" << g_mv_init_att << std::endl;
  std::cout << "NAM_A2A6A_MV_FINAL_ATT=" << g_mv_final_att << std::endl;
  std::cout << "NAM_A2A6A_MV_INIT_W=" << g_mv_init_w << std::endl;
  std::cout << "NAM_A2A6A_MV_FINAL_W=" << g_mv_final_w << std::endl;
  std::cout << "NAM_A2A6A_UV_INIT_POS=" << g_uv_init_pos << std::endl;
  std::cout << "NAM_A2A6A_UV_FINAL_POS=" << g_uv_final_pos << std::endl;
  std::cout << "NAM_A2A6A_UV_INIT_VEL=" << g_uv_init_vel << std::endl;
  std::cout << "NAM_A2A6A_UV_FINAL_VEL=" << g_uv_final_vel << std::endl;
  std::cout << "NAM_A2A6A_UV_INIT_ATT=" << g_uv_init_att << std::endl;
  std::cout << "NAM_A2A6A_UV_FINAL_ATT=" << g_uv_final_att << std::endl;
  std::cout << "NAM_A2A6A_UV_INIT_W=" << g_uv_init_w << std::endl;
  std::cout << "NAM_A2A6A_UV_FINAL_W=" << g_uv_final_w << std::endl;
}

TEST(NamZInitReport, MeasuredMaxima)
{
  std::cout << "NAM_A2A6A_MAX_B_FD=" << g_max_B_fd << std::endl;
  std::cout << "NAM_A2A6A_MAX_PQQ=" << g_max_Pqq << std::endl;
  std::cout << "NAM_A2A6A_MAX_COMMIT=" << g_max_commit << std::endl;
  std::cout << "NAM_A2A6A_MAX_Q_NORM=" << g_max_q_norm << std::endl;
  std::cout << "NAM_A2A6A_MAX_RADIAL=" << g_max_radial << std::endl;
  std::cout << "NAM_A2A6A_MIN_EIG=" << g_min_eig << std::endl;
  std::cout << "NAM_A2A6A_MC_REL=" << g_mc_rel << std::endl;
  std::cout << "NAM_A2A6A_DUP_NEG=" << g_dup_neg << std::endl;
  EXPECT_GT(g_max_B_fd, 0.0);
  EXPECT_GT(g_dup_neg, 0.0);
}
