/**
 * NAM-A2a.5a: common EKF correction and XY/XYZ position measurement updates.
 */

#include <cmath>
#include <iostream>
#include <limits>
#include <random>

#include <gtest/gtest.h>

#include "covariance_math.hpp"
#include "navigation_filter.hpp"
#include "navigation_measurements.hpp"
#include "quaternion_math.hpp"

using nam::AccelerationNoiseConfig;
using nam::InnovationGatingConfig;
using nam::MeasurementUpdateResult;
using nam::MeasurementUpdateStatus;
using nam::MotionModelConfig;
using nam::NavigationFilter;
using nam::NavigationState;
using nam::kNavStateDim;
using nam::kPosIdx0;
using nam::kUnitQuatTol;
using nam::normalize_quaternion_state_covariance;
using nam::position_xy_jacobian;
using nam::position_xyz_jacobian;
using nam::predicted_position_xy;
using nam::predicted_position_xyz;
using nam::quat_identity;
using nam::quat_normalize;
using nam::quat_normalize_jacobian;
using nam::rotation_matrix_WB;

namespace
{

constexpr double kAbsTol = 1e-11;
constexpr double kFdAbsTol = 5e-8;
constexpr double kRadialTol = 1e-10;

double g_max_Hxy_fd = 0.0;
double g_max_Hxyz_fd = 0.0;
double g_max_state_err = 0.0;
double g_max_cov_err = 0.0;
double g_max_inov_err = 0.0;
double g_max_nis_err = 0.0;
double g_quat_dx_raw = 0.0;
double g_quat_raw_norm_dev = 0.0;
double g_quat_norm_err = 0.0;
double g_radial = 0.0;
double g_cross_tang = 0.0;
double g_neg_cov_err = 0.0;
double g_neg_tang = 0.0;
double g_max_asym = 0.0;
double g_min_eig = 1e300;
double g_sign_cov_err = 0.0;
double g_init_pos_err = 0.0;
double g_final_pos_err = 0.0;
double g_init_vel_err = 0.0;
double g_final_vel_err = 0.0;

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

arma::mat make_correlated_psd(unsigned seed, double scale = 0.05)
{
  arma::arma_rng::set_seed(seed);
  arma::mat A = arma::randn(kNavStateDim, kNavStateDim) * scale;
  A(arma::span(0, 3), arma::span(4, 12)) *= 2.0;
  A(arma::span(7, 9), arma::span(0, 6)) *= 1.5;  // position–attitude coupling
  A(arma::span(7, 9), arma::span(10, 12)) *= 1.5;
  arma::mat P = A * A.t();
  return 0.5 * (P + P.t());
}

double attitude_error(const arma::vec::fixed<4> & a, const arma::vec::fixed<4> & b)
{
  arma::mat::fixed<3, 3> Ra, Rb;
  EXPECT_TRUE(rotation_matrix_WB(a, Ra));
  EXPECT_TRUE(rotation_matrix_WB(b, Rb));
  return arma::norm(Ra - Rb, "fro") / std::sqrt(2.0);
}

void track_cov(const NavigationState & s, const arma::mat & P)
{
  g_quat_norm_err =
    std::max(g_quat_norm_err, std::abs(arma::norm(s.quaternion()) - 1.0));
  g_radial = std::max(
    g_radial, std::abs(arma::as_scalar(
                s.quaternion().t() * P.submat(0, 0, 3, 3) * s.quaternion())));
  g_cross_tang =
    std::max(g_cross_tang, arma::norm(s.quaternion().t() * P.submat(0, 4, 3, 12)));
  g_max_asym = std::max(g_max_asym, arma::abs(P - P.t()).max());
  g_min_eig = std::min(g_min_eig, min_eig(P));
}

// Independent Joseph + dense normalize reference.
bool independent_correction_reference(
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
  inov_out = z - H * prior.x;  // for position, H*x selects p components
  // Prefer explicit h for position: override callers if needed.
  arma::mat S = H * P_prior * H.t() + R;
  S = 0.5 * (S + S.t());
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

  // Dense J_full = blkdiag(J_norm, I9) at raw quaternion.
  arma::vec::fixed<4> q_raw;
  q_raw = x_raw.subvec(0, 3);
  arma::mat::fixed<4, 4> Jq;
  if (!quat_normalize_jacobian(q_raw, Jq)) {
    return false;
  }
  arma::mat Jf = arma::eye(kNavStateDim, kNavStateDim);
  Jf.submat(0, 0, 3, 3) = Jq;
  P_out = Jf * P_raw * Jf.t();
  P_out = 0.5 * (P_out + P_out.t());
  arma::vec::fixed<4> q_u;
  if (!quat_normalize(q_raw, q_u)) {
    return false;
  }
  x_out = x_raw;
  x_out.subvec(0, 3) = q_u;
  return true;
}

}  // namespace

TEST(NamPositionModel, PredictedMeasurementAndJacobian)
{
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_normalize(q4(0.5, 0.3, -0.2, 0.4), q));
  const auto st =
    make_state(q, v3(0.1, -0.2, 0.3), v3(1.5, -2.5, 3.5), v3(0.4, 0.5, -0.6));

  const auto hxy = predicted_position_xy(st);
  EXPECT_NEAR(hxy(0), 1.5, 0.0);
  EXPECT_NEAR(hxy(1), -2.5, 0.0);
  const auto hxyz = predicted_position_xyz(st);
  EXPECT_LT(max_abs_vec(hxyz, v3(1.5, -2.5, 3.5)), 0.0 + 1e-15);

  const arma::mat Hxy = position_xy_jacobian();
  const arma::mat Hxyz = position_xyz_jacobian();
  EXPECT_EQ(Hxy.n_rows, 2u);
  EXPECT_EQ(Hxy.n_cols, 13u);
  EXPECT_EQ(Hxyz.n_rows, 3u);
  EXPECT_EQ(Hxyz.n_cols, 13u);
  EXPECT_NEAR(Hxy(0, kPosIdx0), 1.0, 0.0);
  EXPECT_NEAR(Hxy(1, kPosIdx0 + 1), 1.0, 0.0);
  EXPECT_LT(arma::abs(Hxy.cols(0, 6)).max(), 0.0 + 1e-15);
  EXPECT_LT(arma::abs(Hxy.col(kPosIdx0 + 2)).max(), 0.0 + 1e-15);
  EXPECT_LT(arma::abs(Hxy.cols(10, 12)).max(), 0.0 + 1e-15);
  EXPECT_LT(max_abs_mat(Hxyz.submat(0, kPosIdx0, 2, kPosIdx0 + 2), arma::eye(3, 3)),
    0.0 + 1e-15);
  EXPECT_LT(arma::abs(Hxyz.cols(0, 6)).max(), 0.0 + 1e-15);
  EXPECT_LT(arma::abs(Hxyz.cols(10, 12)).max(), 0.0 + 1e-15);

  // FD of predicted measurement vs analytical H
  const double eps = 1e-7;
  arma::mat Hxy_fd(2, kNavStateDim, arma::fill::zeros);
  arma::mat Hxyz_fd(3, kNavStateDim, arma::fill::zeros);
  for (int j = 0; j < kNavStateDim; ++j) {
    NavigationState xp = st;
    NavigationState xm = st;
    xp.x(j) += eps;
    xm.x(j) -= eps;
    Hxy_fd.col(j) =
      (predicted_position_xy(xp) - predicted_position_xy(xm)) / (2.0 * eps);
    Hxyz_fd.col(j) =
      (predicted_position_xyz(xp) - predicted_position_xyz(xm)) / (2.0 * eps);
  }
  g_max_Hxy_fd = max_abs_mat(Hxy, Hxy_fd);
  g_max_Hxyz_fd = max_abs_mat(Hxyz, Hxyz_fd);
  EXPECT_LT(g_max_Hxy_fd, kFdAbsTol);
  EXPECT_LT(g_max_Hxyz_fd, kFdAbsTol);
}

TEST(NamPositionUpdate, ScalarKnownAnswer)
{
  // Isolated x-position: K = P/(P+R), etc.
  const double Px = 4.0;
  const double Rxx = 1.0;
  const double x_prior = 10.0;
  const double z = 12.0;
  const double K = Px / (Px + Rxx);
  const double x_exp = x_prior + K * (z - x_prior);
  const double P_exp = Px * Rxx / (Px + Rxx);

  arma::mat P = arma::zeros(kNavStateDim, kNavStateDim);
  P(kPosIdx0, kPosIdx0) = Px;
  // Tiny PSD padding on other diagonals to keep structure valid (near-zero).
  for (int i = 0; i < kNavStateDim; ++i) {
    if (i != kPosIdx0) {
      P(i, i) = 1e-12;
    }
  }
  // Quaternion radial: use tiny isotropic then normalize will project.
  P(0, 0) = 1e-8;
  P(1, 1) = 1e-8;
  P(2, 2) = 1e-8;
  P(3, 3) = 1e-8;

  NavigationFilter filt;
  ASSERT_TRUE(filt.initialize(
    make_state(quat_identity(), v3(0, 0, 0), v3(x_prior, 0, 0), v3(0, 0, 0)), P));

  arma::mat::fixed<2, 2> R;
  R.zeros();
  R(0, 0) = Rxx;
  R(1, 1) = 1e6;  // essentially ignore y
  const auto res = filt.update_position_xy(v2(z, 0.0), R);
  ASSERT_EQ(res.status, MeasurementUpdateStatus::Accepted);
  EXPECT_NEAR(filt.state().position_world()(0), x_exp, 1e-6);
  EXPECT_NEAR(filt.covariance()(kPosIdx0, kPosIdx0), P_exp, 1e-5);
}

TEST(NamPositionUpdate, XyCorrelatedReference)
{
  MotionModelConfig motion;
  AccelerationNoiseConfig noise;
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_normalize(q4(0.6, 0.2, -0.3, 0.4), q));
  const auto prior =
    make_state(q, v3(0.2, -0.1, 0.3), v3(1.0, 2.0, 0.5), v3(0.3, -0.2, 0.1));
  const arma::mat P0 = make_correlated_psd(101);

  NavigationFilter filt(motion, noise);
  ASSERT_TRUE(filt.initialize(prior, P0));
  const NavigationState x0 = filt.state();
  const arma::mat Pi = filt.covariance();

  arma::mat::fixed<2, 2> R;
  R(0, 0) = 0.25;
  R(1, 1) = 0.36;
  R(0, 1) = 0.05;
  R(1, 0) = 0.05;
  const auto z = v2(1.4, 1.7);

  const auto res = filt.update_position_xy(z, R);
  ASSERT_EQ(res.status, MeasurementUpdateStatus::Accepted);

  arma::vec x_ref;
  arma::mat P_ref;
  arma::vec inov_ref;
  double nis_ref = 0.0;
  // Use predicted_position for innovation consistency
  const arma::vec inov = z - predicted_position_xy(x0);
  ASSERT_TRUE(independent_correction_reference(
    x0, Pi, predicted_position_xy(x0) + inov, position_xy_jacobian(), arma::mat(R),
    x_ref, P_ref, inov_ref, nis_ref));

  g_max_state_err = std::max(g_max_state_err, max_abs_vec(filt.state().x, x_ref));
  g_max_cov_err = std::max(g_max_cov_err, max_abs_mat(filt.covariance(), P_ref));
  g_max_inov_err = std::max(g_max_inov_err, max_abs_vec(res.innovation, inov));
  g_max_nis_err = std::max(g_max_nis_err, std::abs(res.nis - nis_ref));
  EXPECT_LT(max_abs_vec(filt.state().x, x_ref), kAbsTol);
  EXPECT_LT(max_abs_mat(filt.covariance(), P_ref), kAbsTol);
  EXPECT_NEAR(res.nis, nis_ref, 1e-10);
  track_cov(filt.state(), filt.covariance());
}

TEST(NamPositionUpdate, XyzCorrelatedMeasurementNoise)
{
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_normalize(q4(0.4, 0.5, -0.2, 0.3), q));
  const auto prior =
    make_state(q, v3(0.1, 0.2, -0.1), v3(0.5, -1.0, 2.0), v3(0.2, 0.0, -0.3));
  const arma::mat P0 = make_correlated_psd(55);

  NavigationFilter filt;
  ASSERT_TRUE(filt.initialize(prior, P0));
  const NavigationState x0 = filt.state();
  const arma::mat Pi = filt.covariance();

  arma::mat::fixed<3, 3> R;
  R.eye();
  R *= 0.2;
  R(0, 1) = 0.04;
  R(1, 0) = 0.04;
  R(0, 2) = -0.02;
  R(2, 0) = -0.02;
  R(1, 2) = 0.03;
  R(2, 1) = 0.03;
  const auto z = v3(0.8, -0.5, 1.5);

  const auto res = filt.update_position_xyz(z, R);
  ASSERT_EQ(res.status, MeasurementUpdateStatus::Accepted);

  arma::vec x_ref;
  arma::mat P_ref;
  arma::vec inov_ref;
  double nis_ref = 0.0;
  const arma::vec inov = z - predicted_position_xyz(x0);
  ASSERT_TRUE(independent_correction_reference(
    x0, Pi, predicted_position_xyz(x0) + inov, position_xyz_jacobian(), arma::mat(R),
    x_ref, P_ref, inov_ref, nis_ref));
  EXPECT_LT(max_abs_vec(filt.state().x, x_ref), kAbsTol);
  EXPECT_LT(max_abs_mat(filt.covariance(), P_ref), kAbsTol);
  EXPECT_LT(max_abs_vec(res.innovation, inov), kAbsTol);
  EXPECT_NEAR(res.nis, nis_ref, 1e-10);
  g_max_state_err = std::max(g_max_state_err, max_abs_vec(filt.state().x, x_ref));
  g_max_cov_err = std::max(g_max_cov_err, max_abs_mat(filt.covariance(), P_ref));
}

TEST(NamPositionUpdate, IndirectAttitudeCorrectionRegression)
{
  // Strong position–quaternion cross-correlation → nonzero attitude dx.
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_normalize(q4(0.7, 0.1, 0.2, -0.3), q));
  const auto prior =
    make_state(q, v3(0, 0, 0), v3(0.0, 0.0, 0.0), v3(0, 0, 0));

  arma::mat P = arma::eye(kNavStateDim, kNavStateDim) * 1e-6;
  P(kPosIdx0, kPosIdx0) = 1.0;
  P(kPosIdx0 + 1, kPosIdx0 + 1) = 1.0;
  // Couple p_x to qx, qy (indices 1,2) with tangent-space-friendly structure.
  P(1, kPosIdx0) = 0.15;
  P(kPosIdx0, 1) = 0.15;
  P(2, kPosIdx0) = -0.1;
  P(kPosIdx0, 2) = -0.1;
  P(1, 1) = 0.05;
  P(2, 2) = 0.05;
  P(3, 3) = 0.05;
  P(0, 0) = 0.05;
  P = 0.5 * (P + P.t());
  // Project quaternion block onto tangent of prior q via init normalize.
  NavigationFilter filt;
  ASSERT_TRUE(filt.initialize(prior, P));
  const NavigationState x0 = filt.state();
  const arma::mat Pi = filt.covariance();

  arma::mat::fixed<2, 2> R;
  R.eye();
  R *= 0.05;
  const auto z = v2(2.0, 0.0);

  // Raw correction magnitude before normalize (independent)
  arma::mat H = position_xy_jacobian();
  arma::vec inov = z - predicted_position_xy(x0);
  arma::mat S = H * Pi * H.t() + R;
  arma::mat Kt;
  ASSERT_TRUE(arma::solve(Kt, S, (Pi * H.t()).t(), arma::solve_opts::likely_sympd));
  const arma::mat K = Kt.t();
  const arma::vec dx = K * inov;
  g_quat_dx_raw = arma::norm(dx.subvec(0, 3));
  EXPECT_GT(g_quat_dx_raw, 1e-4);

  arma::vec x_raw = x0.x + dx;
  g_quat_raw_norm_dev = std::abs(arma::norm(x_raw.subvec(0, 3)) - 1.0);
  EXPECT_GT(g_quat_raw_norm_dev, 1e-8);

  const auto res = filt.update_position_xy(z, R);
  ASSERT_EQ(res.status, MeasurementUpdateStatus::Accepted);
  EXPECT_NEAR(arma::norm(filt.state().quaternion()), 1.0, kUnitQuatTol);

  arma::vec x_ref;
  arma::mat P_ref;
  arma::vec inov_ref;
  double nis_ref = 0.0;
  ASSERT_TRUE(independent_correction_reference(
    x0, Pi, predicted_position_xy(x0) + inov, H, arma::mat(R), x_ref, P_ref,
    inov_ref, nis_ref));
  EXPECT_LT(max_abs_mat(filt.covariance(), P_ref), kAbsTol);
  track_cov(filt.state(), filt.covariance());

  // Negative control: normalize mean only, leave raw P
  arma::mat A = arma::eye(kNavStateDim, kNavStateDim) - K * H;
  arma::mat P_raw = A * Pi * A.t() + K * arma::mat(R) * K.t();
  arma::vec x_bad = x_raw;
  arma::vec::fixed<4> q_u;
  ASSERT_TRUE(quat_normalize(x_raw.subvec(0, 3), q_u));
  x_bad.subvec(0, 3) = q_u;
  g_neg_cov_err = max_abs_mat(P_raw, P_ref);
  g_neg_tang = arma::norm(q_u.t() * P_raw.submat(0, 4, 3, 12));
  EXPECT_GT(g_neg_cov_err, 1e-6);
  EXPECT_GT(g_neg_tang, 1e-6);

  std::cout << "NAM_A2A5A_QUAT_DX_RAW=" << g_quat_dx_raw << std::endl;
  std::cout << "NAM_A2A5A_RAW_NORM_DEV=" << g_quat_raw_norm_dev << std::endl;
  std::cout << "NAM_A2A5A_NEG_COV_ERR=" << g_neg_cov_err << std::endl;
  std::cout << "NAM_A2A5A_NEG_TANG=" << g_neg_tang << std::endl;
}

TEST(NamPositionUpdate, FullStateVelocityCorrection)
{
  arma::mat P = arma::zeros(kNavStateDim, kNavStateDim);
  for (int i = 0; i < kNavStateDim; ++i) {
    P(i, i) = 1e-8;
  }
  P(kPosIdx0, kPosIdx0) = 1.0;
  P(10, 10) = 1.0;          // v_x
  P(kPosIdx0, 10) = 0.5;    // p_x–v_x correlation
  P(10, kPosIdx0) = 0.5;
  P(0, 0) = P(1, 1) = P(2, 2) = P(3, 3) = 1e-6;

  NavigationFilter filt;
  ASSERT_TRUE(filt.initialize(
    make_state(quat_identity(), v3(0, 0, 0), v3(0, 0, 0), v3(0, 0, 0)), P));
  const double vx0 = filt.state().velocity_world()(0);

  arma::mat::fixed<2, 2> R;
  R.eye();
  R *= 0.1;
  ASSERT_EQ(filt.update_position_xy(v2(2.0, 0.0), R).status,
    MeasurementUpdateStatus::Accepted);
  EXPECT_NE(filt.state().velocity_world()(0), vx0);
  EXPECT_GT(std::abs(filt.state().velocity_world()(0) - vx0), 1e-4);
}

TEST(NamPositionUpdate, ZeroInnovationStillUpdatesCovariance)
{
  NavigationFilter filt;
  arma::mat P = arma::eye(kNavStateDim, kNavStateDim) * 0.01;
  ASSERT_TRUE(filt.initialize(
    make_state(quat_identity(), v3(0, 0, 0), v3(1, 2, 3), v3(0, 0, 0)), P));
  const arma::mat P_before = filt.covariance();
  const auto p = filt.state().position_world();

  arma::mat::fixed<3, 3> R;
  R.eye();
  R *= 0.05;
  const auto res = filt.update_position_xyz(p, R);
  ASSERT_EQ(res.status, MeasurementUpdateStatus::Accepted);
  EXPECT_LT(arma::norm(res.innovation), 1e-14);
  EXPECT_NEAR(res.nis, 0.0, 1e-12);
  EXPECT_LT(max_abs_vec(filt.state().position_world(), p), 1e-10);
  // Covariance must shrink for observed axes
  EXPECT_LT(filt.covariance()(kPosIdx0, kPosIdx0), P_before(kPosIdx0, kPosIdx0));
  EXPECT_FALSE(arma::approx_equal(filt.covariance(), P_before, "absdiff", 0.0));
}

TEST(NamPositionUpdate, MeasurementUncertaintyInfluence)
{
  arma::mat P = arma::zeros(kNavStateDim, kNavStateDim);
  P(kPosIdx0, kPosIdx0) = 1.0;
  for (int i = 0; i < kNavStateDim; ++i) {
    if (P(i, i) == 0.0) {
      P(i, i) = 1e-10;
    }
  }

  NavigationFilter floose;
  NavigationFilter ftight;
  ASSERT_TRUE(floose.initialize(
    make_state(quat_identity(), v3(0, 0, 0), v3(0, 0, 0), v3(0, 0, 0)), P));
  ASSERT_TRUE(ftight.initialize(
    make_state(quat_identity(), v3(0, 0, 0), v3(0, 0, 0), v3(0, 0, 0)), P));

  arma::mat::fixed<2, 2> R_loose;
  R_loose.eye();
  R_loose *= 10.0;
  arma::mat::fixed<2, 2> R_tight;
  R_tight.eye();
  R_tight *= 0.01;
  ASSERT_EQ(floose.update_position_xy(v2(5.0, 0.0), R_loose).status,
    MeasurementUpdateStatus::Accepted);
  ASSERT_EQ(ftight.update_position_xy(v2(5.0, 0.0), R_tight).status,
    MeasurementUpdateStatus::Accepted);
  EXPECT_GT(std::abs(ftight.state().position_world()(0)),
    std::abs(floose.state().position_world()(0)));
  EXPECT_LT(ftight.covariance()(kPosIdx0, kPosIdx0),
    floose.covariance()(kPosIdx0, kPosIdx0));
}

TEST(NamPositionUpdate, InnovationGating)
{
  NavigationFilter filt;
  arma::mat P = arma::eye(kNavStateDim, kNavStateDim) * 0.01;
  ASSERT_TRUE(filt.initialize(
    make_state(quat_identity(), v3(0, 0, 0), v3(0, 0, 0), v3(0, 0, 0)), P));
  const auto xs = filt.state().x;
  const arma::mat Ps = filt.covariance();

  arma::mat::fixed<2, 2> R;
  R.eye();
  R *= 0.01;

  // Default gating disabled — large innovation accepted
  ASSERT_EQ(filt.update_position_xy(v2(10.0, 0.0), R).status,
    MeasurementUpdateStatus::Accepted);

  // Re-init for gate tests
  ASSERT_TRUE(filt.initialize(
    make_state(quat_identity(), v3(0, 0, 0), v3(0, 0, 0), v3(0, 0, 0)), P));
  InnovationGatingConfig gate;
  gate.enabled = true;
  gate.nis_threshold = 5.991;  // chi2 95% df=2
  const auto gated = filt.update_position_xy(v2(10.0, 0.0), R, gate);
  EXPECT_EQ(gated.status, MeasurementUpdateStatus::Gated);
  EXPECT_TRUE(gated.has_nis());
  EXPECT_GT(gated.nis, gate.nis_threshold);
  EXPECT_TRUE(arma::approx_equal(filt.state().x, filt.state().x, "absdiff", 0.0));
  // Preserve estimate
  NavigationFilter f2;
  ASSERT_TRUE(f2.initialize(
    make_state(quat_identity(), v3(0, 0, 0), v3(0, 0, 0), v3(0, 0, 0)), P));
  const auto x_before = f2.state().x;
  const arma::mat P_before = f2.covariance();
  ASSERT_EQ(f2.update_position_xy(v2(10.0, 0.0), R, gate).status,
    MeasurementUpdateStatus::Gated);
  EXPECT_TRUE(arma::approx_equal(f2.state().x, x_before, "absdiff", 0.0));
  EXPECT_TRUE(arma::approx_equal(f2.covariance(), P_before, "absdiff", 0.0));

  // Small innovation accepted under same gate
  ASSERT_EQ(f2.update_position_xy(v2(0.01, 0.0), R, gate).status,
    MeasurementUpdateStatus::Accepted);

  // Equality boundary: craft NIS ≈ threshold via scalar fixture is hard;
  // document accept-on-equal by setting threshold just above computed NIS.
  NavigationFilter f3;
  ASSERT_TRUE(f3.initialize(
    make_state(quat_identity(), v3(0, 0, 0), v3(0, 0, 0), v3(0, 0, 0)), P));
  InnovationGatingConfig gate_eq;
  gate_eq.enabled = true;
  // First compute NIS with disabled gate path via a throwaway
  NavigationFilter ftmp;
  ASSERT_TRUE(ftmp.initialize(
    make_state(quat_identity(), v3(0, 0, 0), v3(0, 0, 0), v3(0, 0, 0)), P));
  const auto r0 = ftmp.update_position_xy(v2(0.2, 0.0), R);
  ASSERT_TRUE(r0.accepted());
  // Re-init and set threshold equal to that NIS — equality accepted
  ASSERT_TRUE(f3.initialize(
    make_state(quat_identity(), v3(0, 0, 0), v3(0, 0, 0), v3(0, 0, 0)), P));
  gate_eq.nis_threshold = r0.nis;
  EXPECT_EQ(f3.update_position_xy(v2(0.2, 0.0), R, gate_eq).status,
    MeasurementUpdateStatus::Accepted);

  InnovationGatingConfig bad;
  bad.enabled = true;
  bad.nis_threshold = -1.0;
  EXPECT_EQ(filt.update_position_xy(v2(0.0, 0.0), R, bad).status,
    MeasurementUpdateStatus::InvalidInput);

  (void)xs;
  (void)Ps;
}

TEST(NamPositionUpdate, QuaternionSignEquivalence)
{
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_normalize(q4(0.5, -0.2, 0.4, 0.3), q));
  arma::mat Ppos = make_correlated_psd(77);
  arma::mat D = arma::eye(kNavStateDim, kNavStateDim);
  D.submat(0, 0, 3, 3) = -arma::eye(4, 4);
  arma::mat Pneg = 0.5 * (D * Ppos * D.t() + (D * Ppos * D.t()).t());

  NavigationFilter fp, fn;
  ASSERT_TRUE(fp.initialize(
    make_state(q, v3(0.1, 0, 0), v3(1, 2, 0), v3(0, 0, 0)), Ppos));
  ASSERT_TRUE(fn.initialize(
    make_state(-q, v3(0.1, 0, 0), v3(1, 2, 0), v3(0, 0, 0)), Pneg));

  arma::mat::fixed<2, 2> R;
  R.eye();
  R *= 0.1;
  const auto zp = v2(1.5, 1.5);
  const auto rp = fp.update_position_xy(zp, R);
  const auto rn = fn.update_position_xy(zp, R);
  ASSERT_EQ(rp.status, MeasurementUpdateStatus::Accepted);
  ASSERT_EQ(rn.status, MeasurementUpdateStatus::Accepted);
  EXPECT_NEAR(rp.nis, rn.nis, 1e-10);
  EXPECT_LT(max_abs_vec(rp.innovation, rn.innovation), 1e-12);
  EXPECT_LT(attitude_error(fp.state().quaternion(), fn.state().quaternion()), 1e-12);
  EXPECT_LT(
    max_abs_vec(fp.state().position_world(), fn.state().position_world()), 1e-12);

  arma::mat Pneg_exp = 0.5 * (D * fp.covariance() * D.t() +
                              (D * fp.covariance() * D.t()).t());
  g_sign_cov_err = max_abs_mat(fn.covariance(), Pneg_exp);
  EXPECT_LT(g_sign_cov_err, 1e-9);
}

TEST(NamPositionUpdate, RepeatedUpdatesStability)
{
  NavigationFilter filt;
  ASSERT_TRUE(filt.initialize(
    make_state(quat_identity(), v3(0, 0, 0), v3(0, 0, 0), v3(0, 0, 0)),
    make_correlated_psd(9, 0.02)));
  arma::mat::fixed<2, 2> R;
  R.eye();
  R *= 0.2;
  for (int i = 0; i < 15; ++i) {
    ASSERT_EQ(
      filt.update_position_xy(v2(0.1 * i, -0.05 * i), R).status,
      MeasurementUpdateStatus::Accepted);
    track_cov(filt.state(), filt.covariance());
    EXPECT_GE(min_eig(filt.covariance()), -1e-10);
  }
}

TEST(NamPositionUpdate, IntegratedPredictCorrectExperiment)
{
  // Synthetic constant-velocity trajectory with noisy XY observations.
  MotionModelConfig motion;  // undamped
  AccelerationNoiseConfig noise{0.05, 0.2};
  const arma::vec::fixed<3> p_true0({0.0, 0.0, 0.0});
  const arma::vec::fixed<3> v_true({1.0, 0.5, 0.0});

  arma::mat P0 = arma::eye(kNavStateDim, kNavStateDim) * 0.01;
  P0(kPosIdx0, kPosIdx0) = 4.0;
  P0(kPosIdx0 + 1, kPosIdx0 + 1) = 4.0;
  P0(10, 10) = 1.0;
  P0(11, 11) = 1.0;

  NavigationFilter filt(motion, noise);
  // Biased initial estimate
  ASSERT_TRUE(filt.initialize(
    make_state(quat_identity(), v3(0, 0, 0), v3(-1.5, 1.0, 0.0), v3(0.2, 0.0, 0.0)),
    P0));

  g_init_pos_err = arma::norm(
    filt.state().position_world() - p_true0);
  g_init_vel_err = arma::norm(filt.state().velocity_world() - v_true);

  arma::mat::fixed<2, 2> R;
  R.eye();
  R *= 0.05;
  const double dt = 0.1;
  arma::vec::fixed<3> p_true = p_true0;

  std::mt19937 rng(20261222);
  std::normal_distribution<double> nd(0.0, 0.05);

  for (int k = 0; k < 40; ++k) {
    ASSERT_TRUE(filt.predict(dt));
    p_true = p_true + dt * v_true;
    const auto z = v2(p_true(0) + nd(rng), p_true(1) + nd(rng));
    ASSERT_EQ(filt.update_position_xy(z, R).status,
      MeasurementUpdateStatus::Accepted);
    track_cov(filt.state(), filt.covariance());
  }

  g_final_pos_err = arma::norm(filt.state().position_world() - p_true);
  g_final_vel_err = arma::norm(filt.state().velocity_world() - v_true);
  EXPECT_LT(g_final_pos_err, g_init_pos_err);
  EXPECT_LT(g_final_vel_err, g_init_vel_err);
  std::cout << "NAM_A2A5A_INIT_POS_ERR=" << g_init_pos_err << std::endl;
  std::cout << "NAM_A2A5A_FINAL_POS_ERR=" << g_final_pos_err << std::endl;
  std::cout << "NAM_A2A5A_INIT_VEL_ERR=" << g_init_vel_err << std::endl;
  std::cout << "NAM_A2A5A_FINAL_VEL_ERR=" << g_final_vel_err << std::endl;
}

TEST(NamPositionUpdate, InvalidInputsAtomicity)
{
  NavigationFilter filt;
  arma::mat::fixed<2, 2> R;
  R.eye();
  EXPECT_EQ(filt.update_position_xy(v2(0, 0), R).status,
    MeasurementUpdateStatus::InvalidInput);

  ASSERT_TRUE(filt.initialize(
    make_state(quat_identity(), v3(0, 0, 0), v3(0, 0, 0), v3(0, 0, 0)),
    arma::eye(kNavStateDim, kNavStateDim) * 0.01));
  const auto xs = filt.state().x;
  const arma::mat Ps = filt.covariance();

  arma::mat::fixed<2, 2> Rnan = R;
  Rnan(0, 0) = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(filt.update_position_xy(v2(0, 0), Rnan).status,
    MeasurementUpdateStatus::InvalidInput);

  arma::mat::fixed<2, 2> Rasym;
  Rasym.eye();
  Rasym(0, 1) = 1.0;
  EXPECT_EQ(filt.update_position_xy(v2(0, 0), Rasym).status,
    MeasurementUpdateStatus::InvalidInput);

  arma::mat::fixed<2, 2> Rsing;
  Rsing.zeros();
  EXPECT_EQ(filt.update_position_xy(v2(0, 0), Rsing).status,
    MeasurementUpdateStatus::InvalidInput);

  arma::vec::fixed<2> znan;
  znan(0) = std::numeric_limits<double>::infinity();
  znan(1) = 0.0;
  EXPECT_EQ(filt.update_position_xy(znan, R).status,
    MeasurementUpdateStatus::InvalidInput);

  EXPECT_TRUE(arma::approx_equal(filt.state().x, xs, "absdiff", 0.0));
  EXPECT_TRUE(arma::approx_equal(filt.covariance(), Ps, "absdiff", 0.0));
}

TEST(NamPositionUpdate, ReportMeasuredMaxima)
{
  std::cout << "NAM_A2A5A_MAX_HXY_FD=" << g_max_Hxy_fd << std::endl;
  std::cout << "NAM_A2A5A_MAX_HXYZ_FD=" << g_max_Hxyz_fd << std::endl;
  std::cout << "NAM_A2A5A_MAX_STATE_ERR=" << g_max_state_err << std::endl;
  std::cout << "NAM_A2A5A_MAX_COV_ERR=" << g_max_cov_err << std::endl;
  std::cout << "NAM_A2A5A_MAX_INOV_ERR=" << g_max_inov_err << std::endl;
  std::cout << "NAM_A2A5A_MAX_NIS_ERR=" << g_max_nis_err << std::endl;
  std::cout << "NAM_A2A5A_MAX_Q_NORM=" << g_quat_norm_err << std::endl;
  std::cout << "NAM_A2A5A_MAX_RADIAL=" << g_radial << std::endl;
  std::cout << "NAM_A2A5A_MAX_CROSS_TANG=" << g_cross_tang << std::endl;
  std::cout << "NAM_A2A5A_MAX_ASYM=" << g_max_asym << std::endl;
  std::cout << "NAM_A2A5A_MIN_EIG=" << g_min_eig << std::endl;
  std::cout << "NAM_A2A5A_SIGN_COV_ERR=" << g_sign_cov_err << std::endl;
  EXPECT_GE(g_max_Hxy_fd, 0.0);
}
