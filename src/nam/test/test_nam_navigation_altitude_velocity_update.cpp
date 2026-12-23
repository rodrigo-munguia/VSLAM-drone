/**
 * NAM-A2a.5b: scalar altitude and world-frame velocity measurement updates.
 */

#include <cmath>
#include <iostream>
#include <limits>
#include <random>

#include <gtest/gtest.h>

#include "navigation_filter.hpp"
#include "navigation_measurements.hpp"
#include "quaternion_math.hpp"

using nam::AccelerationNoiseConfig;
using nam::InnovationGatingConfig;
using nam::MeasurementUpdateStatus;
using nam::MotionModelConfig;
using nam::NavigationFilter;
using nam::NavigationState;
using nam::altitude_jacobian;
using nam::kNavStateDim;
using nam::kPosIdx0;
using nam::kUnitQuatTol;
using nam::kVelIdx0;
using nam::predicted_altitude;
using nam::predicted_velocity_world;
using nam::quat_identity;
using nam::quat_normalize;
using nam::quat_normalize_jacobian;
using nam::velocity_world_jacobian;

namespace
{

constexpr double kAbsTol = 1e-11;
constexpr double kFdAbsTol = 5e-8;

double g_max_Hh_fd = 0.0;
double g_max_Hv_fd = 0.0;
double g_max_alt_state = 0.0;
double g_max_vel_state = 0.0;
double g_max_cov = 0.0;
double g_max_q_norm = 0.0;
double g_max_radial = 0.0;
double g_min_eig = 1e300;

// Synthetic experiment metrics
double g_A_init_pos = 0.0, g_A_final_pos = 0.0;
double g_A_init_vel = 0.0, g_A_final_vel = 0.0;
double g_A_final_z = 0.0, g_A_final_vz = 0.0;
double g_B_init_pos = 0.0, g_B_final_pos = 0.0;
double g_B_init_vel = 0.0, g_B_final_vel = 0.0;
double g_B_final_z = 0.0, g_B_final_vz = 0.0;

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

NavigationState make_state(
  const arma::vec::fixed<4> & q,
  const arma::vec::fixed<3> & w,
  const arma::vec::fixed<3> & p,
  const arma::vec::fixed<3> & v)
{
  NavigationState s;
  s.set_quaternion(q);
  s.set_omega_body(w);
  s.set_position_world(p);
  s.set_velocity_world(v);
  return s;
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

arma::mat make_psd(unsigned seed, double scale = 0.04)
{
  arma::arma_rng::set_seed(seed);
  arma::mat A = arma::randn(kNavStateDim, kNavStateDim) * scale;
  A(arma::span(7, 9), arma::span(0, 6)) *= 1.5;
  A(arma::span(10, 12), arma::span(7, 9)) *= 1.5;
  return 0.5 * ((A * A.t()) + (A * A.t()).t());
}

bool independent_correction(
  const NavigationState & prior,
  const arma::mat & P_prior,
  const arma::vec & z,
  const arma::mat & H,
  const arma::mat & R,
  arma::vec & x_out,
  arma::mat & P_out,
  arma::vec & inov_out,
  double & nis_out)
{
  inov_out = z - H * prior.x;
  arma::mat S = 0.5 * ((H * P_prior * H.t() + R) + (H * P_prior * H.t() + R).t());
  arma::vec y;
  if (!arma::solve(y, S, inov_out, arma::solve_opts::likely_sympd)) {
    return false;
  }
  nis_out = arma::as_scalar(inov_out.t() * y);
  arma::mat Kt;
  if (!arma::solve(Kt, S, (P_prior * H.t()).t(), arma::solve_opts::likely_sympd)) {
    return false;
  }
  const arma::mat K = Kt.t();
  arma::vec x_raw = prior.x + K * inov_out;
  arma::mat A = arma::eye(kNavStateDim, kNavStateDim) - K * H;
  arma::mat P_raw = A * P_prior * A.t() + K * R * K.t();

  arma::vec::fixed<4> q_raw;
  q_raw = x_raw.subvec(0, 3);
  arma::mat::fixed<4, 4> Jq;
  if (!quat_normalize_jacobian(q_raw, Jq)) {
    return false;
  }
  arma::mat Jf = arma::eye(kNavStateDim, kNavStateDim);
  Jf.submat(0, 0, 3, 3) = Jq;
  P_out = 0.5 * (Jf * P_raw * Jf.t() + (Jf * P_raw * Jf.t()).t());
  arma::vec::fixed<4> q_u;
  if (!quat_normalize(q_raw, q_u)) {
    return false;
  }
  x_out = x_raw;
  x_out.subvec(0, 3) = q_u;
  return true;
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

TEST(NamAltVelModel, IndependentJacobianFiniteDifferences)
{
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_normalize(q4(0.5, 0.2, -0.3, 0.4), q));
  const auto st =
    make_state(q, v3(0.2, -0.1, 0.3), v3(1.0, -2.0, 3.5), v3(0.4, 0.5, -0.6));

  EXPECT_NEAR(predicted_altitude(st), 3.5, 0.0);
  EXPECT_LT(max_abs_vec(predicted_velocity_world(st), v3(0.4, 0.5, -0.6)), 1e-15);

  const arma::mat Hh = altitude_jacobian();
  const arma::mat Hv = velocity_world_jacobian();
  EXPECT_EQ(Hh.n_rows, 1u);
  EXPECT_EQ(Hh.n_cols, 13u);
  EXPECT_EQ(Hv.n_rows, 3u);
  EXPECT_EQ(Hv.n_cols, 13u);
  EXPECT_NEAR(Hh(0, kPosIdx0 + 2), 1.0, 0.0);
  EXPECT_LT(arma::abs(Hh.cols(0, kPosIdx0 + 1)).max(), 1e-15);
  EXPECT_LT(arma::abs(Hh.cols(kVelIdx0, 12)).max(), 1e-15);
  EXPECT_LT(max_abs_mat(Hv.submat(0, kVelIdx0, 2, kVelIdx0 + 2), arma::eye(3, 3)),
    1e-15);
  EXPECT_LT(arma::abs(Hv.cols(0, 9)).max(), 1e-15);

  const double eps = 1e-7;
  arma::mat Hh_fd(1, kNavStateDim, arma::fill::zeros);
  arma::mat Hv_fd(3, kNavStateDim, arma::fill::zeros);
  for (int j = 0; j < kNavStateDim; ++j) {
    NavigationState xp = st;
    NavigationState xm = st;
    xp.x(j) += eps;
    xm.x(j) -= eps;
    Hh_fd(0, j) =
      (predicted_altitude(xp) - predicted_altitude(xm)) / (2.0 * eps);
    Hv_fd.col(j) =
      (predicted_velocity_world(xp) - predicted_velocity_world(xm)) /
      (2.0 * eps);
  }
  g_max_Hh_fd = max_abs_mat(Hh, Hh_fd);
  g_max_Hv_fd = max_abs_mat(Hv, Hv_fd);
  EXPECT_LT(g_max_Hh_fd, kFdAbsTol);
  EXPECT_LT(g_max_Hv_fd, kFdAbsTol);
}

TEST(NamAltitudeUpdate, ScalarKnownAnswerAndEnuSign)
{
  const double Pz = 4.0;
  const double Rh = 1.0;
  const double z_prior = 10.0;
  const double z_meas = 12.0;
  const double K = Pz / (Pz + Rh);
  const double z_exp = z_prior + K * (z_meas - z_prior);
  const double P_exp = Pz * Rh / (Pz + Rh);

  arma::mat P = arma::eye(kNavStateDim, kNavStateDim) * 1e-10;
  P(kPosIdx0 + 2, kPosIdx0 + 2) = Pz;

  NavigationFilter filt;
  ASSERT_TRUE(filt.initialize(
    make_state(quat_identity(), v3(0, 0, 0), v3(0, 0, z_prior), v3(0, 0, 0)),
    P));

  // ENU: measurement above predicted Z → positive innovation
  const auto res_hi = filt.update_altitude(z_meas, Rh);
  ASSERT_EQ(res_hi.status, MeasurementUpdateStatus::Accepted);
  EXPECT_GT(res_hi.innovation(0), 0.0);
  EXPECT_NEAR(filt.state().position_world()(2), z_exp, 1e-6);
  EXPECT_NEAR(filt.covariance()(kPosIdx0 + 2, kPosIdx0 + 2), P_exp, 1e-5);

  // Below → negative innovation; no home latching (absolute Z)
  NavigationFilter f2;
  ASSERT_TRUE(f2.initialize(
    make_state(quat_identity(), v3(0, 0, 0), v3(0, 0, 5.0), v3(0, 0, 0)),
    P));
  const auto res_lo = f2.update_altitude(3.0, Rh);
  ASSERT_EQ(res_lo.status, MeasurementUpdateStatus::Accepted);
  EXPECT_NEAR(res_lo.innovation(0), 3.0 - 5.0, 1e-12);
  EXPECT_LT(res_lo.innovation(0), 0.0);
  // First measurement does not establish a zero datum
  EXPECT_NE(f2.state().position_world()(2), 0.0);
}

TEST(NamAltitudeUpdate, CrossCorrelationAndIndirectAttitude)
{
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_normalize(q4(0.7, 0.1, 0.2, -0.3), q));
  arma::mat P = arma::eye(kNavStateDim, kNavStateDim) * 1e-6;
  P(kPosIdx0 + 2, kPosIdx0 + 2) = 1.0;
  P(12, 12) = 1.0;  // v_z
  P(kPosIdx0 + 2, 12) = 0.4;
  P(12, kPosIdx0 + 2) = 0.4;
  P(1, kPosIdx0 + 2) = 0.12;
  P(kPosIdx0 + 2, 1) = 0.12;
  P(1, 1) = 0.05;
  P(2, 2) = 0.05;
  P(3, 3) = 0.05;
  P(0, 0) = 0.05;
  P = 0.5 * (P + P.t());

  NavigationFilter filt;
  ASSERT_TRUE(filt.initialize(
    make_state(q, v3(0, 0, 0), v3(0, 0, 1.0), v3(0, 0, 0)), P));
  const NavigationState x0 = filt.state();
  const arma::mat Pi = filt.covariance();
  const double vz0 = x0.velocity_world()(2);
  const auto q0 = x0.quaternion();

  const auto res = filt.update_altitude(3.0, 0.1);
  ASSERT_EQ(res.status, MeasurementUpdateStatus::Accepted);
  EXPECT_NE(filt.state().velocity_world()(2), vz0);
  EXPECT_GT(arma::norm(filt.state().quaternion() - q0), 1e-6);

  arma::vec x_ref;
  arma::mat P_ref;
  arma::vec inov;
  double nis = 0.0;
  arma::vec z(1);
  z(0) = 3.0;
  ASSERT_TRUE(independent_correction(
    x0, Pi, z, altitude_jacobian(), arma::mat(1, 1, arma::fill::ones) * 0.1,
    x_ref, P_ref, inov, nis));
  g_max_alt_state = max_abs_vec(filt.state().x, x_ref);
  g_max_cov = std::max(g_max_cov, max_abs_mat(filt.covariance(), P_ref));
  EXPECT_LT(g_max_alt_state, kAbsTol);
  EXPECT_LT(max_abs_mat(filt.covariance(), P_ref), kAbsTol);
  track(filt.state(), filt.covariance());
}

TEST(NamVelocityUpdate, DiagonalKnownAnswer)
{
  arma::mat P = arma::eye(kNavStateDim, kNavStateDim) * 1e-10;
  P(10, 10) = 4.0;
  P(11, 11) = 9.0;
  P(12, 12) = 1.0;
  const arma::vec::fixed<3> v0({1.0, 2.0, 3.0});
  const arma::vec::fixed<3> zm({2.0, 0.0, 4.0});
  arma::mat::fixed<3, 3> R;
  R.zeros();
  R(0, 0) = 1.0;
  R(1, 1) = 1.0;
  R(2, 2) = 1.0;

  NavigationFilter filt;
  ASSERT_TRUE(filt.initialize(
    make_state(quat_identity(), v3(0, 0, 0), v3(0, 0, 0), v0), P));

  const auto res = filt.update_velocity_world(zm, R);
  ASSERT_EQ(res.status, MeasurementUpdateStatus::Accepted);

  // Per-axis scalar Kalman
  auto expect_axis = [](double vp, double Pp, double zv, double Rv) {
    const double K = Pp / (Pp + Rv);
    return vp + K * (zv - vp);
  };
  EXPECT_NEAR(filt.state().velocity_world()(0),
    expect_axis(1.0, 4.0, 2.0, 1.0), 1e-6);
  EXPECT_NEAR(filt.state().velocity_world()(1),
    expect_axis(2.0, 9.0, 0.0, 1.0), 1e-6);
  EXPECT_NEAR(filt.state().velocity_world()(2),
    expect_axis(3.0, 1.0, 4.0, 1.0), 1e-6);
  EXPECT_NEAR(filt.covariance()(10, 10), 4.0 * 1.0 / 5.0, 1e-5);
}

TEST(NamVelocityUpdate, CorrelatedRAndFullState)
{
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_normalize(q4(0.6, -0.2, 0.3, 0.4), q));
  const auto prior =
    make_state(q, v3(0.1, 0, 0), v3(1, 2, 3), v3(0.5, -0.2, 0.1));
  const arma::mat P0 = make_psd(202);

  NavigationFilter filt;
  ASSERT_TRUE(filt.initialize(prior, P0));
  const NavigationState x0 = filt.state();
  const arma::mat Pi = filt.covariance();

  arma::mat::fixed<3, 3> R;
  R.eye();
  R *= 0.2;
  R(0, 1) = 0.05;
  R(1, 0) = 0.05;
  R(1, 2) = -0.03;
  R(2, 1) = -0.03;
  const auto z = v3(0.8, 0.0, -0.1);

  const auto res = filt.update_velocity_world(z, R);
  ASSERT_EQ(res.status, MeasurementUpdateStatus::Accepted);

  arma::vec x_ref;
  arma::mat P_ref;
  arma::vec inov;
  double nis = 0.0;
  ASSERT_TRUE(independent_correction(
    x0, Pi, arma::vec(z), velocity_world_jacobian(), arma::mat(R), x_ref, P_ref,
    inov, nis));
  g_max_vel_state = max_abs_vec(filt.state().x, x_ref);
  g_max_cov = std::max(g_max_cov, max_abs_mat(filt.covariance(), P_ref));
  EXPECT_LT(g_max_vel_state, kAbsTol);
  EXPECT_LT(max_abs_mat(filt.covariance(), P_ref), kAbsTol);
  EXPECT_NEAR(res.nis, nis, 1e-10);
  // Position refined through cross-correlation
  EXPECT_GT(arma::norm(filt.state().position_world() - x0.position_world()), 1e-8);
  track(filt.state(), filt.covariance());
}

TEST(NamVelocityUpdate, ObservationIndependentOfAttitude)
{
  const auto v = v3(1.0, -0.5, 0.25);
  arma::vec::fixed<4> q1, q2;
  ASSERT_TRUE(quat_normalize(q4(1, 0, 0, 0), q1));
  ASSERT_TRUE(quat_normalize(q4(0.5, 0.5, 0.5, 0.5), q2));
  const auto s1 = make_state(q1, v3(0.4, 0.1, -0.2), v3(1, 2, 3), v);
  const auto s2 = make_state(q2, v3(-0.2, 0.5, 0.3), v3(-4, 5, 6), v);

  // Predicted world velocity and H depend only on v_W, not on attitude/ω.
  EXPECT_LT(
    max_abs_vec(predicted_velocity_world(s1), predicted_velocity_world(s2)),
    0.0 + 1e-15);
  const arma::mat Hv = velocity_world_jacobian();
  EXPECT_LT(arma::abs(Hv.cols(0, 9)).max(), 0.0 + 1e-15);
  EXPECT_LT(max_abs_mat(Hv.submat(0, kVelIdx0, 2, kVelIdx0 + 2), arma::eye(3, 3)),
    0.0 + 1e-15);
}

TEST(NamAltVelUpdate, InnovationGating)
{
  NavigationFilter filt;
  arma::mat P = arma::eye(kNavStateDim, kNavStateDim) * 0.01;
  ASSERT_TRUE(filt.initialize(
    make_state(quat_identity(), v3(0, 0, 0), v3(0, 0, 0), v3(0, 0, 0)), P));
  const auto xs = filt.state().x;
  const arma::mat Ps = filt.covariance();

  InnovationGatingConfig gate;
  gate.enabled = true;
  gate.nis_threshold = 3.841;  // chi2 95% df=1
  ASSERT_EQ(filt.update_altitude(20.0, 0.01, gate).status,
    MeasurementUpdateStatus::Gated);
  EXPECT_TRUE(arma::approx_equal(filt.state().x, xs, "absdiff", 0.0));
  EXPECT_TRUE(arma::approx_equal(filt.covariance(), Ps, "absdiff", 0.0));

  gate.nis_threshold = 7.815;  // df=3
  arma::mat::fixed<3, 3> R;
  R.eye();
  R *= 0.01;
  ASSERT_EQ(filt.update_velocity_world(v3(10, 10, 10), R, gate).status,
    MeasurementUpdateStatus::Gated);
  EXPECT_TRUE(arma::approx_equal(filt.state().x, xs, "absdiff", 0.0));

  // Accepted small measurement
  ASSERT_EQ(filt.update_altitude(0.01, 0.01, gate).status,
    MeasurementUpdateStatus::Accepted);
}

TEST(NamAltVelUpdate, InvalidInputsAtomicity)
{
  NavigationFilter filt;
  EXPECT_EQ(filt.update_altitude(1.0, 0.1).status,
    MeasurementUpdateStatus::InvalidInput);

  ASSERT_TRUE(filt.initialize(
    make_state(quat_identity(), v3(0, 0, 0), v3(0, 0, 0), v3(0, 0, 0)),
    arma::eye(kNavStateDim, kNavStateDim) * 0.01));
  const auto xs = filt.state().x;
  const arma::mat Ps = filt.covariance();

  EXPECT_EQ(filt.update_altitude(
              std::numeric_limits<double>::quiet_NaN(), 0.1)
              .status,
    MeasurementUpdateStatus::InvalidInput);
  EXPECT_EQ(filt.update_altitude(1.0, 0.0).status,
    MeasurementUpdateStatus::InvalidInput);
  EXPECT_EQ(filt.update_altitude(1.0, -0.1).status,
    MeasurementUpdateStatus::InvalidInput);

  arma::mat::fixed<3, 3> Rasym;
  Rasym.eye();
  Rasym(0, 1) = 1.0;
  EXPECT_EQ(filt.update_velocity_world(v3(0, 0, 0), Rasym).status,
    MeasurementUpdateStatus::InvalidInput);
  arma::mat::fixed<3, 3> Rsing;
  Rsing.zeros();
  EXPECT_EQ(filt.update_velocity_world(v3(0, 0, 0), Rsing).status,
    MeasurementUpdateStatus::InvalidInput);
  arma::vec::fixed<3> vnan;
  vnan(0) = std::numeric_limits<double>::infinity();
  vnan(1) = 0;
  vnan(2) = 0;
  arma::mat::fixed<3, 3> R;
  R.eye();
  EXPECT_EQ(filt.update_velocity_world(vnan, R).status,
    MeasurementUpdateStatus::InvalidInput);

  EXPECT_TRUE(arma::approx_equal(filt.state().x, xs, "absdiff", 0.0));
  EXPECT_TRUE(arma::approx_equal(filt.covariance(), Ps, "absdiff", 0.0));
}

TEST(NamAltVelUpdate, IntegratedSyntheticExperiment)
{
  MotionModelConfig motion;
  AccelerationNoiseConfig noise{0.05, 0.15};
  const arma::vec::fixed<3> v_true({1.0, 0.4, 0.2});
  arma::vec::fixed<3> p_true({0.0, 0.0, 1.0});

  arma::mat P0 = arma::eye(kNavStateDim, kNavStateDim) * 0.01;
  P0(kPosIdx0, kPosIdx0) = 4.0;
  P0(kPosIdx0 + 1, kPosIdx0 + 1) = 4.0;
  P0(kPosIdx0 + 2, kPosIdx0 + 2) = 4.0;
  P0(10, 10) = P0(11, 11) = P0(12, 12) = 1.0;

  const auto x_init = make_state(
    quat_identity(), v3(0, 0, 0), v3(-1.5, 1.0, 0.0), v3(0.2, 0.0, 0.0));

  auto run_cfg = [&](bool with_vel, double & init_pos, double & final_pos,
                     double & init_vel, double & final_vel, double & final_z,
                     double & final_vz) {
    NavigationFilter filt(motion, noise);
    ASSERT_TRUE(filt.initialize(x_init, P0));
    arma::vec::fixed<3> pt = p_true;
    init_pos = arma::norm(filt.state().position_world() - pt);
    init_vel = arma::norm(filt.state().velocity_world() - v_true);

    arma::mat::fixed<2, 2> Rxy;
    Rxy.eye();
    Rxy *= 0.05;
    const double Rh = 0.05;
    arma::mat::fixed<3, 3> Rv;
    Rv.eye();
    Rv *= 0.05;

    std::mt19937 rng(20261223);
    std::normal_distribution<double> nd(0.0, 0.04);
    const double dt = 0.1;
    for (int k = 0; k < 40; ++k) {
      ASSERT_TRUE(filt.predict(dt));
      pt = pt + dt * v_true;
      ASSERT_EQ(
        filt.update_position_xy(v2(pt(0) + nd(rng), pt(1) + nd(rng)), Rxy)
          .status,
        MeasurementUpdateStatus::Accepted);
      // Altitude only — do not also use XYZ Z (avoid duplicate vertical fusion)
      ASSERT_EQ(filt.update_altitude(pt(2) + nd(rng), Rh).status,
        MeasurementUpdateStatus::Accepted);
      if (with_vel) {
        ASSERT_EQ(
          filt.update_velocity_world(
                v3(v_true(0) + nd(rng), v_true(1) + nd(rng),
                  v_true(2) + nd(rng)),
                Rv)
            .status,
          MeasurementUpdateStatus::Accepted);
      }
      track(filt.state(), filt.covariance());
      EXPECT_NEAR(arma::norm(filt.state().quaternion()), 1.0, kUnitQuatTol);
    }
    final_pos = arma::norm(filt.state().position_world() - pt);
    final_vel = arma::norm(filt.state().velocity_world() - v_true);
    final_z = std::abs(filt.state().position_world()(2) - pt(2));
    final_vz = std::abs(filt.state().velocity_world()(2) - v_true(2));
  };

  run_cfg(false, g_A_init_pos, g_A_final_pos, g_A_init_vel, g_A_final_vel,
    g_A_final_z, g_A_final_vz);
  run_cfg(true, g_B_init_pos, g_B_final_pos, g_B_init_vel, g_B_final_vel,
    g_B_final_z, g_B_final_vz);

  EXPECT_LT(g_A_final_pos, g_A_init_pos);
  EXPECT_LT(g_B_final_pos, g_B_init_pos);
  EXPECT_LT(g_A_final_vel, g_A_init_vel);
  EXPECT_LT(g_B_final_vel, g_B_init_vel);

  std::cout << "NAM_A2A5B_CFG_A_INIT_POS=" << g_A_init_pos << std::endl;
  std::cout << "NAM_A2A5B_CFG_A_FINAL_POS=" << g_A_final_pos << std::endl;
  std::cout << "NAM_A2A5B_CFG_A_INIT_VEL=" << g_A_init_vel << std::endl;
  std::cout << "NAM_A2A5B_CFG_A_FINAL_VEL=" << g_A_final_vel << std::endl;
  std::cout << "NAM_A2A5B_CFG_A_FINAL_Z=" << g_A_final_z << std::endl;
  std::cout << "NAM_A2A5B_CFG_A_FINAL_VZ=" << g_A_final_vz << std::endl;
  std::cout << "NAM_A2A5B_CFG_B_INIT_POS=" << g_B_init_pos << std::endl;
  std::cout << "NAM_A2A5B_CFG_B_FINAL_POS=" << g_B_final_pos << std::endl;
  std::cout << "NAM_A2A5B_CFG_B_INIT_VEL=" << g_B_init_vel << std::endl;
  std::cout << "NAM_A2A5B_CFG_B_FINAL_VEL=" << g_B_final_vel << std::endl;
  std::cout << "NAM_A2A5B_CFG_B_FINAL_Z=" << g_B_final_z << std::endl;
  std::cout << "NAM_A2A5B_CFG_B_FINAL_VZ=" << g_B_final_vz << std::endl;
}

TEST(NamAltVelUpdate, ReportMeasuredMaxima)
{
  std::cout << "NAM_A2A5B_MAX_HH_FD=" << g_max_Hh_fd << std::endl;
  std::cout << "NAM_A2A5B_MAX_HV_FD=" << g_max_Hv_fd << std::endl;
  std::cout << "NAM_A2A5B_MAX_ALT_STATE=" << g_max_alt_state << std::endl;
  std::cout << "NAM_A2A5B_MAX_VEL_STATE=" << g_max_vel_state << std::endl;
  std::cout << "NAM_A2A5B_MAX_COV=" << g_max_cov << std::endl;
  std::cout << "NAM_A2A5B_MAX_Q_NORM=" << g_max_q_norm << std::endl;
  std::cout << "NAM_A2A5B_MAX_RADIAL=" << g_max_radial << std::endl;
  std::cout << "NAM_A2A5B_MIN_EIG=" << g_min_eig << std::endl;
  EXPECT_GE(g_max_Hh_fd, 0.0);
}
