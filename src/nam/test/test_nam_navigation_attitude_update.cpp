/**
 * NAM-A2a.5c: quaternion attitude measurement update and AHRS compatibility.
 */

#include <cmath>
#include <iostream>
#include <limits>
#include <random>

#include <gtest/gtest.h>

#include "ahrs_compatibility.hpp"
#include "covariance_math.hpp"
#include "navigation_filter.hpp"
#include "navigation_measurements.hpp"
#include "quaternion_math.hpp"

using nam::AccelerationNoiseConfig;
using nam::InnovationGatingConfig;
using nam::MeasurementUpdateStatus;
using nam::MotionModelConfig;
using nam::NavigationFilter;
using nam::NavigationState;
using nam::attitude_noise_transform;
using nam::attitude_observation_jacobian;
using nam::kAttitudeSignAmbiguityTol;
using nam::kNavStateDim;
using nam::kOmegaIdx0;
using nam::kQuatIdx0;
using nam::kUnitQuatTol;
using nam::local_angular_covariance_from_ros_rpy;
using nam::prepare_aligned_attitude_measurement;
using nam::predicted_attitude_observation;
using nam::quat_align_sign;
using nam::quat_conjugate;
using nam::quat_exp_map;
using nam::quat_identity;
using nam::quat_multiply;
using nam::quat_normalize;
using nam::quat_normalize_jacobian;
using nam::quaternion_from_ros_rpy;
using nam::quaternion_from_ros_xyzw;
using nam::relative_quaternion_observation;
using nam::ros_rpy_to_local_angular_jacobian;
using nam::rotation_matrix_WB;
using nam::skew3;
using nam::transform_attitude_observation_covariance;

namespace
{

constexpr double kAbsTol = 1e-11;
constexpr double kFdAbsTol = 5e-8;
constexpr double kFdEps = 1e-7;

double g_max_H_fd = 0.0;
double g_max_T_fd = 0.0;
double g_max_M_fd = 0.0;
double g_neg_ctrl = 0.0;
double g_max_state = 0.0;
double g_max_cov = 0.0;
double g_max_q_norm = 0.0;
double g_max_radial = 0.0;
double g_min_eig = 1e300;
double g_mc_rel = 0.0;
double g_init_pos = 0.0, g_final_pos = 0.0;
double g_init_vel = 0.0, g_final_vel = 0.0;
double g_init_att = 0.0, g_final_att = 0.0;
double g_init_w = 0.0, g_final_w = 0.0;

arma::vec::fixed<3> v3(double a, double b, double c)
{
  return arma::vec::fixed<3>({a, b, c});
}

arma::vec::fixed<4> q4(double w, double x, double y, double z)
{
  return arma::vec::fixed<4>({w, x, y, z});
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

// Sign-invariant physical attitude error [rad]: angle of relative rotation.
double attitude_error_rad(
  const arma::vec::fixed<4> & q_est, const arma::vec::fixed<4> & q_true)
{
  arma::vec::fixed<4> qe, qt, qa;
  if (!quat_normalize(q_est, qe) || !quat_normalize(q_true, qt)) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  qa = quat_align_sign(qe, qt);
  const arma::vec::fixed<4> q_rel = quat_multiply(quat_conjugate(qt), qa);
  const double s = std::max(-1.0, std::min(1.0, q_rel(0)));
  return 2.0 * std::acos(std::abs(s));
}

arma::mat make_psd(unsigned seed, double scale = 0.02)
{
  arma::arma_rng::set_seed(seed);
  arma::mat A = arma::randn(kNavStateDim, kNavStateDim) * scale;
  return 0.5 * ((A * A.t()) + (A * A.t()).t());
}

arma::mat tangent_quat_cov(double s = 0.01)
{
  arma::mat Pq = arma::eye(4, 4) * s;
  Pq(0, 0) = 1e-12;  // near-radial null for unit q≈I
  return Pq;
}

bool independent_attitude_correction(
  const NavigationState & prior,
  const arma::mat & P_prior,
  const arma::vec::fixed<4> & q_meas,
  const arma::mat::fixed<3, 3> & R_theta,
  arma::vec & x_out,
  arma::mat & P_out,
  arma::vec & inov_out,
  double & nis_out)
{
  const arma::vec::fixed<4> q_ref = prior.quaternion();
  arma::vec::fixed<4> q_al;
  if (!prepare_aligned_attitude_measurement(q_meas, q_ref, q_al)) {
    return false;
  }
  arma::mat::fixed<3, 3> R_obs;
  if (!transform_attitude_observation_covariance(q_ref, q_al, R_theta, R_obs)) {
    return false;
  }
  arma::vec::fixed<3> h;
  if (!predicted_attitude_observation(prior, q_ref, h)) {
    return false;
  }
  const arma::vec::fixed<3> z = relative_quaternion_observation(q_ref, q_al);
  inov_out = z - h;
  arma::mat H;
  if (!attitude_observation_jacobian(prior, q_ref, H)) {
    return false;
  }
  arma::mat S = 0.5 * ((H * P_prior * H.t() + R_obs) +
                       (H * P_prior * H.t() + R_obs).t());
  arma::vec y;
  if (!arma::solve(y, S, inov_out, arma::solve_opts::likely_sympd)) {
    return false;
  }
  nis_out = arma::as_scalar(inov_out.t() * y);
  arma::mat Kt;
  if (!arma::solve(
        Kt, S, (P_prior * H.t()).t(), arma::solve_opts::likely_sympd)) {
    return false;
  }
  const arma::mat K = Kt.t();
  arma::vec x_raw = prior.x + K * inov_out;
  arma::mat A = arma::eye(kNavStateDim, kNavStateDim) - K * H;
  arma::mat P_raw = A * P_prior * A.t() + K * R_obs * K.t();
  if (!nam::normalize_quaternion_state_covariance(x_raw, P_raw)) {
    return false;
  }
  x_out = x_raw;
  P_out = P_raw;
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

TEST(NamAttitudeModel, KnownAnswerObservation)
{
  const auto q_ref = quat_identity();
  arma::vec::fixed<3> h;
  ASSERT_TRUE(predicted_attitude_observation(
    make_state(q_ref, v3(0, 0, 0), v3(0, 0, 0), v3(0, 0, 0)), q_ref, h));
  EXPECT_LT(arma::norm(h), 1e-15);

  // +10° about body X
  arma::vec::fixed<4> qx;
  ASSERT_TRUE(quat_exp_map(v3(10.0 * M_PI / 180.0, 0, 0), qx));
  const auto z = relative_quaternion_observation(q_ref, qx);
  EXPECT_NEAR(z(0), 2.0 * std::sin(5.0 * M_PI / 180.0), 1e-12);
  EXPECT_NEAR(z(1), 0.0, 1e-12);
  EXPECT_NEAR(z(2), 0.0, 1e-12);

  arma::vec::fixed<4> qxm;
  ASSERT_TRUE(quat_exp_map(v3(-10.0 * M_PI / 180.0, 0, 0), qxm));
  const auto zm = relative_quaternion_observation(q_ref, qxm);
  EXPECT_LT(zm(0), 0.0);
  EXPECT_NEAR(zm(0), -z(0), 1e-12);

  // Nontrivial prior: relative still measured about body of q_ref
  arma::vec::fixed<4> q0;
  ASSERT_TRUE(quat_normalize(q4(0.6, 0.2, -0.3, 0.4), q0));
  arma::vec::fixed<4> d;
  ASSERT_TRUE(quat_exp_map(v3(0, 0.05, 0), d));
  const arma::vec::fixed<4> qm = quat_multiply(q0, d);
  const auto zr = relative_quaternion_observation(q0, qm);
  EXPECT_NEAR(zr(0), 0.0, 1e-10);
  EXPECT_NEAR(zr(1), 2.0 * std::sin(0.025), 1e-10);
  EXPECT_NEAR(zr(2), 0.0, 1e-10);
}

TEST(NamAttitudeModel, JacobianFiniteDifferencesAndRadial)
{
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_normalize(q4(0.5, 0.3, -0.2, 0.4), q));
  const auto st =
    make_state(q, v3(0.1, -0.2, 0.05), v3(1, 2, 3), v3(0.4, -0.1, 0.2));
  const arma::vec::fixed<4> q_ref = st.quaternion();

  arma::mat H;
  ASSERT_TRUE(attitude_observation_jacobian(st, q_ref, H));
  EXPECT_EQ(H.n_rows, 3u);
  EXPECT_EQ(H.n_cols, 13u);
  EXPECT_LT(arma::abs(H.cols(4, 12)).max(), 1e-15);

  // H_q q ≈ 0 (normalization radial)
  EXPECT_LT(arma::norm(H.cols(0, 3) * q_ref), 1e-10);

  arma::mat H_fd(3, kNavStateDim, arma::fill::zeros);
  for (int j = 0; j < kNavStateDim; ++j) {
    NavigationState xp = st;
    NavigationState xm = st;
    xp.x(j) += kFdEps;
    xm.x(j) -= kFdEps;
    arma::vec::fixed<3> hp, hm;
    ASSERT_TRUE(predicted_attitude_observation(xp, q_ref, hp));
    ASSERT_TRUE(predicted_attitude_observation(xm, q_ref, hm));
    H_fd.col(j) = (hp - hm) / (2.0 * kFdEps);
  }
  g_max_H_fd = max_abs_mat(H, H_fd);
  EXPECT_LT(g_max_H_fd, kFdAbsTol);

  // Negative control: recompute q_ref from perturbed state
  arma::mat H_bad(3, kNavStateDim, arma::fill::zeros);
  for (int j = 0; j < kNavStateDim; ++j) {
    NavigationState xp = st;
    NavigationState xm = st;
    xp.x(j) += kFdEps;
    xm.x(j) -= kFdEps;
    arma::vec::fixed<3> hp, hm;
    ASSERT_TRUE(predicted_attitude_observation(xp, xp.quaternion(), hp));
    ASSERT_TRUE(predicted_attitude_observation(xm, xm.quaternion(), hm));
    H_bad.col(j) = (hp - hm) / (2.0 * kFdEps);
  }
  g_neg_ctrl = max_abs_mat(H, H_bad);
  EXPECT_GT(g_neg_ctrl, 1e-3);

  // Nonunit quaternion input to h (normalize inside)
  NavigationState sn = st;
  sn.x.subvec(0, 3) *= 1.7;
  arma::mat Hn;
  ASSERT_TRUE(attitude_observation_jacobian(sn, q_ref, Hn));
  arma::mat Hn_fd(3, kNavStateDim, arma::fill::zeros);
  for (int j = 0; j < 4; ++j) {
    NavigationState xp = sn;
    NavigationState xm = sn;
    xp.x(j) += kFdEps;
    xm.x(j) -= kFdEps;
    arma::vec::fixed<3> hp, hm;
    ASSERT_TRUE(predicted_attitude_observation(xp, q_ref, hp));
    ASSERT_TRUE(predicted_attitude_observation(xm, q_ref, hm));
    Hn_fd.col(j) = (hp - hm) / (2.0 * kFdEps);
  }
  EXPECT_LT(max_abs_mat(Hn.cols(0, 3), Hn_fd.cols(0, 3)), kFdAbsTol);
}

TEST(NamAttitudeModel, NoiseTransformFiniteDifferences)
{
  arma::vec::fixed<4> q_ref, q_meas;
  ASSERT_TRUE(quat_normalize(q4(0.7, 0.1, 0.2, -0.3), q_ref));
  arma::vec::fixed<4> d;
  ASSERT_TRUE(quat_exp_map(v3(0.08, -0.05, 0.04), d));
  q_meas = quat_multiply(q_ref, d);
  q_meas = quat_align_sign(q_meas, q_ref);

  const arma::vec::fixed<4> q_rel =
    quat_multiply(quat_conjugate(q_ref), q_meas);
  const arma::mat::fixed<3, 3> T = attitude_noise_transform(q_rel);

  // Identity relative → T = I
  arma::mat::fixed<3, 3> Ti;
  Ti.eye();
  EXPECT_LT(
    max_abs_mat(attitude_noise_transform(quat_identity()), Ti), 1e-15);

  auto z_of = [&](const arma::vec::fixed<3> & dth) {
    arma::vec::fixed<4> dq;
    EXPECT_TRUE(quat_exp_map(dth, dq));
    const arma::vec::fixed<4> qm = quat_multiply(q_meas, dq);
    return relative_quaternion_observation(q_ref, qm);
  };

  arma::mat::fixed<3, 3> T_fd;
  T_fd.zeros();
  for (int j = 0; j < 3; ++j) {
    arma::vec::fixed<3> ep, em;
    ep.zeros();
    em.zeros();
    ep(j) = kFdEps;
    em(j) = -kFdEps;
    T_fd.col(j) = (z_of(ep) - z_of(em)) / (2.0 * kFdEps);
  }
  g_max_T_fd = max_abs_mat(T, T_fd);
  EXPECT_LT(g_max_T_fd, kFdAbsTol);

  // Also match 2 E L(q_rel) J_exp(0)
  arma::mat::fixed<4, 3> Jexp;
  ASSERT_TRUE(nam::quat_exp_map_jacobian(v3(0, 0, 0), Jexp));
  const arma::mat::fixed<3, 3> T2 =
    2.0 * nam::attitude_vector_selector() *
    nam::quat_left_multiply_matrix(q_rel) * Jexp;
  EXPECT_LT(max_abs_mat(T, T2), 1e-12);

  arma::mat::fixed<3, 3> Rth;
  Rth.eye();
  Rth(0, 1) = Rth(1, 0) = 0.002;
  Rth(1, 1) = 0.04;
  Rth(2, 2) = 0.01;
  arma::mat::fixed<3, 3> Robs;
  ASSERT_TRUE(
    transform_attitude_observation_covariance(q_ref, q_meas, Rth, Robs));
  EXPECT_LT(max_abs_mat(Robs, T * Rth * T.t()), 1e-14);
  EXPECT_GT(min_eig(Robs), 0.0);
}

TEST(NamAttitudeModel, MonteCarloObservationCovariance)
{
  constexpr unsigned kSeed = 42;
  constexpr int kN = 4000;
  arma::vec::fixed<4> q_ref;
  ASSERT_TRUE(quat_normalize(q4(0.8, 0.1, -0.2, 0.3), q_ref));
  arma::vec::fixed<4> d0;
  ASSERT_TRUE(quat_exp_map(v3(0.03, -0.02, 0.015), d0));
  const arma::vec::fixed<4> q_meas =
    quat_align_sign(quat_multiply(q_ref, d0), q_ref);

  arma::mat::fixed<3, 3> Rth;
  Rth.zeros();
  Rth(0, 0) = 1e-4;
  Rth(1, 1) = 4e-4;
  Rth(2, 2) = 2.25e-4;
  Rth(0, 1) = Rth(1, 0) = 5e-5;

  arma::mat::fixed<3, 3> Robs;
  ASSERT_TRUE(
    transform_attitude_observation_covariance(q_ref, q_meas, Rth, Robs));

  std::mt19937 rng(kSeed);
  std::normal_distribution<double> n01(0.0, 1.0);
  arma::mat L;
  ASSERT_TRUE(arma::chol(L, Rth, "lower"));

  arma::mat::fixed<3, 3> emp;
  emp.zeros();
  arma::vec::fixed<3> mean;
  mean.zeros();
  for (int i = 0; i < kN; ++i) {
    arma::vec::fixed<3> z;
    z(0) = n01(rng);
    z(1) = n01(rng);
    z(2) = n01(rng);
    const arma::vec::fixed<3> dth = L * z;
    arma::vec::fixed<4> dq;
    ASSERT_TRUE(quat_exp_map(dth, dq));
    const arma::vec::fixed<3> obs = relative_quaternion_observation(
      q_ref, quat_multiply(q_meas, dq));
    mean += obs;
    emp += obs * obs.t();
  }
  mean /= static_cast<double>(kN);
  emp = emp / static_cast<double>(kN) - mean * mean.t();
  g_mc_rel = max_abs_mat(emp, Robs) / std::max(1e-12, arma::abs(Robs).max());
  // Sampling uncertainty ~ O(1/sqrt(N)) ≈ 0.016; allow generous margin
  EXPECT_LT(g_mc_rel, 0.15);
}

TEST(NamAttitudeUpdate, SignEquivalenceAndAmbiguity)
{
  arma::vec::fixed<4> q0;
  ASSERT_TRUE(quat_normalize(q4(0.6, 0.2, 0.3, -0.1), q0));
  arma::mat P = arma::eye(kNavStateDim, kNavStateDim) * 1e-4;
  P.submat(0, 0, 3, 3) = tangent_quat_cov(0.02);

  arma::vec::fixed<4> d;
  ASSERT_TRUE(quat_exp_map(v3(0.05, 0, 0), d));
  const arma::vec::fixed<4> qm = quat_multiply(q0, d);

  NavigationFilter fa, fb;
  ASSERT_TRUE(fa.initialize(make_state(q0, v3(0, 0, 0), v3(0, 0, 0), v3(0, 0, 0)), P));
  ASSERT_TRUE(fb.initialize(make_state(q0, v3(0, 0, 0), v3(0, 0, 0), v3(0, 0, 0)), P));
  arma::mat::fixed<3, 3> R;
  R.eye();
  R *= 1e-4;
  const auto ra = fa.update_attitude(qm, R);
  const auto rb = fb.update_attitude(-qm, R);
  ASSERT_EQ(ra.status, MeasurementUpdateStatus::Accepted);
  ASSERT_EQ(rb.status, MeasurementUpdateStatus::Accepted);
  EXPECT_LT(max_abs_vec(ra.innovation, rb.innovation), 1e-12);
  EXPECT_NEAR(ra.nis, rb.nis, 1e-12);
  EXPECT_LT(attitude_error_rad(fa.state().quaternion(), fb.state().quaternion()),
    1e-10);
  EXPECT_LT(max_abs_mat(fa.covariance(), fb.covariance()), 1e-12);

  // Ambiguous ~180°
  arma::vec::fixed<4> q180;
  ASSERT_TRUE(quat_exp_map(v3(M_PI, 0, 0), q180));
  NavigationFilter f3;
  ASSERT_TRUE(f3.initialize(
    make_state(quat_identity(), v3(0, 0, 0), v3(0, 0, 0), v3(0, 0, 0)), P));
  const auto x_before = f3.state().x;
  const auto P_before = f3.covariance();
  // Exact antipodal relative: q_meas · q_ref = 0
  EXPECT_EQ(
    f3.update_attitude(q4(0, 1, 0, 0), R).status,
    MeasurementUpdateStatus::InvalidInput);
  EXPECT_LT(max_abs_vec(f3.state().x, x_before), 1e-15);
  EXPECT_LT(max_abs_mat(f3.covariance(), P_before), 1e-15);
  (void)q180;
  (void)kAttitudeSignAmbiguityTol;
}

TEST(NamAttitudeUpdate, KnownAnswerAndZeroInnovation)
{
  arma::mat P = arma::eye(kNavStateDim, kNavStateDim) * 1e-8;
  P.submat(0, 0, 3, 3) = tangent_quat_cov(0.04);

  NavigationFilter f0;
  ASSERT_TRUE(f0.initialize(
    make_state(quat_identity(), v3(0, 0, 0), v3(0, 0, 0), v3(0, 0, 0)), P));
  arma::mat::fixed<3, 3> R;
  R.eye();
  R *= 0.01;
  const auto r0 = f0.update_attitude(quat_identity(), R);
  ASSERT_EQ(r0.status, MeasurementUpdateStatus::Accepted);
  EXPECT_LT(arma::norm(r0.innovation), 1e-14);
  EXPECT_NEAR(r0.nis, 0.0, 1e-12);
  EXPECT_LT(attitude_error_rad(f0.state().quaternion(), quat_identity()), 1e-12);
  // Covariance should reduce in the attitude tangent directions
  EXPECT_LT(f0.covariance()(1, 1), P(1, 1));

  NavigationFilter f1;
  ASSERT_TRUE(f1.initialize(
    make_state(quat_identity(), v3(0, 0, 0), v3(0, 0, 0), v3(0, 0, 0)), P));
  arma::vec::fixed<4> qm;
  ASSERT_TRUE(quat_exp_map(v3(0.1, 0, 0), qm));
  const auto r1 = f1.update_attitude(qm, R);
  ASSERT_EQ(r1.status, MeasurementUpdateStatus::Accepted);
  EXPECT_GT(r1.innovation(0), 0.0);
  // Corrected attitude moves toward measurement
  EXPECT_LT(
    attitude_error_rad(f1.state().quaternion(), qm),
    attitude_error_rad(quat_identity(), qm));

  arma::vec x_ref;
  arma::mat P_ref;
  arma::vec inov;
  double nis = 0.0;
  ASSERT_TRUE(independent_attitude_correction(
    make_state(quat_identity(), v3(0, 0, 0), v3(0, 0, 0), v3(0, 0, 0)), P, qm,
    R, x_ref, P_ref, inov, nis));
  g_max_state = max_abs_vec(f1.state().x, x_ref);
  g_max_cov = max_abs_mat(f1.covariance(), P_ref);
  EXPECT_LT(g_max_state, kAbsTol);
  EXPECT_LT(g_max_cov, kAbsTol);
  track(f1.state(), f1.covariance());
}

TEST(NamAttitudeUpdate, FullCorrelatedAndIndirectOmega)
{
  arma::vec::fixed<4> q0;
  ASSERT_TRUE(quat_normalize(q4(0.55, 0.2, -0.25, 0.35), q0));
  arma::mat P = make_psd(7, 0.03);
  // Strengthen quat–omega correlation
  P(1, kOmegaIdx0) = P(kOmegaIdx0, 1) = 0.008;
  P(2, kOmegaIdx0 + 1) = P(kOmegaIdx0 + 1, 2) = 0.006;
  P = 0.5 * (P + P.t());
  // Ensure PSD via nearest: add diagonal if needed
  if (min_eig(P) < 1e-8) {
    P += arma::eye(kNavStateDim, kNavStateDim) * (1e-6 - min_eig(P));
  }

  const auto prior0 =
    make_state(q0, v3(0.2, -0.1, 0.05), v3(1, -2, 3), v3(0.5, 0.1, -0.2));
  NavigationFilter filt;
  ASSERT_TRUE(filt.initialize(prior0, P));
  // Independent reference must use the committed post-init estimate.
  const NavigationState prior = filt.state();
  const arma::mat Pi = filt.covariance();
  const double w0 = prior.omega_body()(0);

  arma::vec::fixed<4> d;
  ASSERT_TRUE(quat_exp_map(v3(0.04, -0.03, 0.02), d));
  const arma::vec::fixed<4> qm = quat_multiply(prior.quaternion(), d);
  arma::mat::fixed<3, 3> R;
  R.eye();
  R(0, 0) = 0.002;
  R(1, 1) = 0.003;
  R(2, 2) = 0.0015;
  R(0, 2) = R(2, 0) = 0.0002;

  const auto res = filt.update_attitude(qm, R);
  ASSERT_EQ(res.status, MeasurementUpdateStatus::Accepted);
  EXPECT_NE(filt.state().omega_body()(0), w0);

  arma::vec x_ref;
  arma::mat P_ref;
  arma::vec inov;
  double nis = 0.0;
  ASSERT_TRUE(independent_attitude_correction(
    prior, Pi, qm, R, x_ref, P_ref, inov, nis));
  EXPECT_LT(max_abs_vec(filt.state().x, x_ref), 1e-10);
  EXPECT_LT(max_abs_mat(filt.covariance(), P_ref), 1e-10);
  EXPECT_NEAR(res.nis, nis, 1e-10);
  track(filt.state(), filt.covariance());
  g_max_state = std::max(g_max_state, max_abs_vec(filt.state().x, x_ref));
  g_max_cov = std::max(g_max_cov, max_abs_mat(filt.covariance(), P_ref));
}

TEST(NamAttitudeUpdate, StateSignEquivalence)
{
  arma::vec::fixed<4> qp;
  ASSERT_TRUE(quat_normalize(q4(0.7, 0.15, 0.2, -0.25), qp));
  arma::mat Pp = make_psd(11, 0.025);
  if (min_eig(Pp) < 1e-8) {
    Pp += arma::eye(kNavStateDim, kNavStateDim) * 1e-5;
  }

  arma::mat D = arma::eye(kNavStateDim, kNavStateDim);
  D.submat(0, 0, 3, 3) = -arma::eye(4, 4);
  const arma::mat Pn = D * Pp * D.t();
  const arma::vec::fixed<4> qn = -qp;

  arma::vec::fixed<4> d;
  ASSERT_TRUE(quat_exp_map(v3(-0.03, 0.04, 0.02), d));
  const arma::vec::fixed<4> qm = quat_multiply(qp, d);
  arma::mat::fixed<3, 3> R;
  R.eye();
  R *= 0.002;

  NavigationFilter fp, fn;
  ASSERT_TRUE(fp.initialize(
    make_state(qp, v3(0.1, 0, 0), v3(1, 0, 0), v3(0, 0, 0)), Pp));
  ASSERT_TRUE(fn.initialize(
    make_state(qn, v3(0.1, 0, 0), v3(1, 0, 0), v3(0, 0, 0)), Pn));

  const auto rp = fp.update_attitude(qm, R);
  const auto rn = fn.update_attitude(qm, R);
  ASSERT_EQ(rp.status, MeasurementUpdateStatus::Accepted);
  ASSERT_EQ(rn.status, MeasurementUpdateStatus::Accepted);
  EXPECT_NEAR(rp.nis, rn.nis, 1e-9);
  EXPECT_LT(
    attitude_error_rad(fp.state().quaternion(), fn.state().quaternion()), 1e-9);
  EXPECT_LT(
    max_abs_vec(fp.state().x.subvec(4, 12), fn.state().x.subvec(4, 12)), 1e-9);
  EXPECT_LT(max_abs_mat(fn.covariance(), D * fp.covariance() * D.t()), 1e-8);
}

TEST(NamAttitudeUpdate, GatingAndInvalidInputs)
{
  arma::mat P = arma::eye(kNavStateDim, kNavStateDim) * 1e-4;
  NavigationFilter filt;
  ASSERT_TRUE(filt.initialize(
    make_state(quat_identity(), v3(0, 0, 0), v3(0, 0, 0), v3(0, 0, 0)), P));
  arma::mat::fixed<3, 3> R;
  R.eye();
  R *= 1e-6;

  InnovationGatingConfig gate;
  gate.enabled = true;
  gate.nis_threshold = 0.01;
  arma::vec::fixed<4> qm;
  ASSERT_TRUE(quat_exp_map(v3(0.5, 0, 0), qm));
  const auto x0 = filt.state().x;
  const auto P0 = filt.covariance();
  ASSERT_EQ(filt.update_attitude(qm, R, gate).status,
    MeasurementUpdateStatus::Gated);
  EXPECT_LT(max_abs_vec(filt.state().x, x0), 1e-15);

  gate.nis_threshold = 1.0e9;  // 0.5 rad vs R=1e-6 ⇒ large NIS
  ASSERT_EQ(filt.update_attitude(qm, R, gate).status,
    MeasurementUpdateStatus::Accepted);

  NavigationFilter bad;
  EXPECT_EQ(
    bad.update_attitude(quat_identity(), R).status,
    MeasurementUpdateStatus::InvalidInput);
  EXPECT_EQ(
    filt.update_attitude(q4(0, 0, 0, 0), R).status,
    MeasurementUpdateStatus::InvalidInput);
  arma::mat::fixed<3, 3> Rasym = R;
  Rasym(0, 1) = 0.5;
  EXPECT_EQ(
    filt.update_attitude(quat_identity(), Rasym).status,
    MeasurementUpdateStatus::InvalidInput);
  arma::mat::fixed<3, 3> Rsing;
  Rsing.zeros();
  EXPECT_EQ(
    filt.update_attitude(quat_identity(), Rsing).status,
    MeasurementUpdateStatus::InvalidInput);
  (void)P0;
}

TEST(NamAttitudeUpdate, LargeDiscrepancyCharacterization)
{
  const double angles_deg[] = {1, 5, 10, 20, 30, 60, 90, 170, 179.9};
  arma::mat P = arma::eye(kNavStateDim, kNavStateDim) * 1e-6;
  P.submat(0, 0, 3, 3) = tangent_quat_cov(0.05);
  arma::mat::fixed<3, 3> R;
  R.eye();
  R *= 0.01;

  std::cout << "NAM_A2A5C_LARGE_DISC:" << std::endl;
  for (double deg : angles_deg) {
    const double th = deg * M_PI / 180.0;
    arma::vec::fixed<4> qm;
    ASSERT_TRUE(quat_exp_map(v3(th, 0, 0), qm));
    NavigationFilter filt;
    ASSERT_TRUE(filt.initialize(
      make_state(quat_identity(), v3(0, 0, 0), v3(0, 0, 0), v3(0, 0, 0)), P));
    const auto res = filt.update_attitude(qm, R);
    const double inov_mag =
      res.has_innovation() ? arma::norm(res.innovation) : NAN;
    const double exact_rot = th;
    const double inov_vs_rot =
      res.has_innovation() ? std::abs(inov_mag - exact_rot) : NAN;
    double cond = NAN;
    if (res.status != MeasurementUpdateStatus::InvalidInput) {
      arma::vec::fixed<4> qal;
      if (prepare_aligned_attitude_measurement(qm, quat_identity(), qal)) {
        arma::mat::fixed<3, 3> Robs;
        if (transform_attitude_observation_covariance(
              quat_identity(), qal, R, Robs)) {
          arma::vec e;
          arma::eig_sym(e, Robs);
          cond = e.max() / std::max(e.min(), 1e-30);
        }
      }
    }
    const double err =
      (res.status == MeasurementUpdateStatus::Accepted)
        ? attitude_error_rad(filt.state().quaternion(), qm)
        : NAN;
    std::cout << "  deg=" << deg << " status=" << static_cast<int>(res.status)
              << " inov=" << inov_mag << " |inov-theta|=" << inov_vs_rot
              << " cond=" << cond << " err=" << err << std::endl;
    if (deg <= 30.0) {
      ASSERT_EQ(res.status, MeasurementUpdateStatus::Accepted);
      EXPECT_LT(err, th);  // moves toward measurement for local cases
    }
  }
}

TEST(NamAttitudeUpdate, RepeatedPredictCorrect)
{
  MotionModelConfig motion;
  motion.lambda_omega = 0.0;
  motion.lambda_v = 0.0;
  AccelerationNoiseConfig noise;
  noise.sigma_alpha = 0.05;
  noise.sigma_accel = 0.01;

  const double dt = 0.05;
  const arma::vec::fixed<3> w_true = v3(0.0, 0.0, 0.4);
  arma::vec::fixed<4> q_true = quat_identity();

  arma::vec::fixed<4> q_err;
  ASSERT_TRUE(quat_exp_map(v3(0.08, -0.05, 0.03), q_err));
  NavigationFilter filt(motion, noise);
  arma::mat P = arma::eye(kNavStateDim, kNavStateDim) * 0.01;
  P.submat(0, 0, 3, 3) = tangent_quat_cov(0.05);
  ASSERT_TRUE(filt.initialize(
    make_state(quat_multiply(q_true, q_err), v3(0.1, 0, 0.2), v3(0, 0, 0),
      v3(0, 0, 0)),
    P));

  g_init_att = attitude_error_rad(filt.state().quaternion(), q_true);
  g_init_w = arma::norm(filt.state().omega_body() - w_true);

  arma::mat::fixed<3, 3> R;
  R.eye();
  R *= 1e-4;
  for (int k = 0; k < 40; ++k) {
    arma::vec::fixed<4> dq;
    ASSERT_TRUE(quat_exp_map(dt * w_true, dq));
    q_true = quat_multiply(q_true, dq);
    arma::vec::fixed<4> qn;
    ASSERT_TRUE(quat_normalize(q_true, qn));
    q_true = qn;
    ASSERT_TRUE(filt.predict(dt));
    ASSERT_EQ(filt.update_attitude(q_true, R).status,
      MeasurementUpdateStatus::Accepted);
  }
  g_final_att = attitude_error_rad(filt.state().quaternion(), q_true);
  g_final_w = arma::norm(filt.state().omega_body() - w_true);
  EXPECT_LT(g_final_att, g_init_att);
  EXPECT_LT(g_final_w, g_init_w);
  track(filt.state(), filt.covariance());
  EXPECT_LT(std::abs(arma::norm(filt.state().quaternion()) - 1.0), kUnitQuatTol);
}

TEST(NamAttitudeUpdate, IntegratedSyntheticExperiment)
{
  MotionModelConfig motion;
  AccelerationNoiseConfig noise;
  noise.sigma_alpha = 0.02;
  noise.sigma_accel = 0.05;

  const double dt = 0.1;
  arma::vec::fixed<4> q_true = quat_identity();
  arma::vec::fixed<3> p_true = v3(0, 0, 10);
  arma::vec::fixed<3> v_true = v3(1.0, 0.2, 0.0);
  arma::vec::fixed<3> w_true = v3(0.0, 0.05, 0.1);

  arma::vec::fixed<4> q_err;
  ASSERT_TRUE(quat_exp_map(v3(0.06, -0.04, 0.03), q_err));
  NavigationFilter filt(motion, noise);
  arma::mat P = arma::eye(kNavStateDim, kNavStateDim) * 0.05;
  P.submat(0, 0, 3, 3) = tangent_quat_cov(0.04);
  ASSERT_TRUE(filt.initialize(
    make_state(
      quat_multiply(q_true, q_err), w_true + v3(0.05, -0.03, 0.02),
      p_true + v3(1.5, -1.0, 0.8), v_true + v3(0.3, -0.2, 0.1)),
    P));

  g_init_pos = arma::norm(filt.state().position_world() - p_true);
  g_init_vel = arma::norm(filt.state().velocity_world() - v_true);
  g_init_att = attitude_error_rad(filt.state().quaternion(), q_true);
  g_init_w = arma::norm(filt.state().omega_body() - w_true);

  arma::mat::fixed<2, 2> Rxy;
  Rxy.eye();
  Rxy *= 0.04;
  const double Rh = 0.05;
  arma::mat::fixed<3, 3> Ratt;
  Ratt.eye();
  Ratt *= 0.002;
  arma::mat::fixed<3, 3> Rv;
  Rv.eye();
  Rv *= 0.01;

  std::mt19937 rng(99);
  std::normal_distribution<double> n01(0.0, 1.0);
  for (int k = 0; k < 30; ++k) {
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
      MeasurementUpdateStatus::Accepted);
    ASSERT_EQ(filt.update_altitude(p_true(2) + 0.05 * n01(rng), Rh).status,
      MeasurementUpdateStatus::Accepted);
    ASSERT_EQ(filt.update_attitude(q_true, Ratt).status,
      MeasurementUpdateStatus::Accepted);
    if (k % 3 == 0) {
      ASSERT_EQ(
        filt
          .update_velocity_world(
            v_true + v3(0.02 * n01(rng), 0.02 * n01(rng), 0.02 * n01(rng)), Rv)
          .status,
        MeasurementUpdateStatus::Accepted);
    }
  }

  g_final_pos = arma::norm(filt.state().position_world() - p_true);
  g_final_vel = arma::norm(filt.state().velocity_world() - v_true);
  g_final_att = attitude_error_rad(filt.state().quaternion(), q_true);
  g_final_w = arma::norm(filt.state().omega_body() - w_true);

  EXPECT_LT(g_final_pos, g_init_pos);
  EXPECT_LT(g_final_vel, g_init_vel);
  EXPECT_LT(g_final_att, g_init_att);
  track(filt.state(), filt.covariance());
  EXPECT_GT(min_eig(filt.covariance()), -1e-9);

  std::cout << "NAM_A2A5C_INT_INIT_POS=" << g_init_pos << std::endl;
  std::cout << "NAM_A2A5C_INT_FINAL_POS=" << g_final_pos << std::endl;
  std::cout << "NAM_A2A5C_INT_INIT_VEL=" << g_init_vel << std::endl;
  std::cout << "NAM_A2A5C_INT_FINAL_VEL=" << g_final_vel << std::endl;
  std::cout << "NAM_A2A5C_INT_INIT_ATT=" << g_init_att << std::endl;
  std::cout << "NAM_A2A5C_INT_FINAL_ATT=" << g_final_att << std::endl;
  std::cout << "NAM_A2A5C_INT_INIT_W=" << g_init_w << std::endl;
  std::cout << "NAM_A2A5C_INT_FINAL_W=" << g_final_w << std::endl;
}

TEST(NamAhrsCompat, RosXyzwAndRpy)
{
  arma::vec::fixed<4> q_exp;
  ASSERT_TRUE(quat_exp_map(v3(0.12, -0.34, 0.56), q_exp));
  // ROS XYZW from NAM WXYZ
  arma::vec::fixed<4> q_nam;
  ASSERT_TRUE(quaternion_from_ros_xyzw(
    q_exp(1), q_exp(2), q_exp(3), q_exp(0), q_nam));
  EXPECT_LT(max_abs_vec(q_nam, q_exp), 1e-14);

  // Known 90° yaw: RPY (0,0,π/2) → rotate body x toward world y
  arma::vec::fixed<4> qy;
  ASSERT_TRUE(quaternion_from_ros_rpy(0.0, 0.0, M_PI / 2.0, qy));
  arma::mat::fixed<3, 3> R;
  ASSERT_TRUE(rotation_matrix_WB(qy, R));
  EXPECT_LT(max_abs_vec(R * v3(1, 0, 0), v3(0, 1, 0)), 1e-12);

  // Match Exp composition
  arma::vec::fixed<4> q_rpy;
  ASSERT_TRUE(quaternion_from_ros_rpy(0.2, -0.3, 0.4, q_rpy));
  arma::vec::fixed<4> qx, qyp, qz;
  ASSERT_TRUE(quat_exp_map(v3(0.2, 0, 0), qx));
  ASSERT_TRUE(quat_exp_map(v3(0, -0.3, 0), qyp));
  ASSERT_TRUE(quat_exp_map(v3(0, 0, 0.4), qz));
  const arma::vec::fixed<4> q_comp =
    quat_multiply(qz, quat_multiply(qyp, qx));
  arma::vec::fixed<4> q_comp_n;
  ASSERT_TRUE(quat_normalize(q_comp, q_comp_n));
  EXPECT_LT(
    attitude_error_rad(q_rpy, q_comp_n), 1e-12);
}

TEST(NamAhrsCompat, RpyCovarianceJacobianFd)
{
  const double roll = 0.25, pitch = -0.15, yaw = 0.4;
  const arma::mat::fixed<3, 3> M =
    ros_rpy_to_local_angular_jacobian(roll, pitch, yaw);

  arma::vec::fixed<4> q0;
  ASSERT_TRUE(quaternion_from_ros_rpy(roll, pitch, yaw, q0));

  auto z_of = [&](double dr, double dp, double dy) {
    arma::vec::fixed<4> qm;
    EXPECT_TRUE(quaternion_from_ros_rpy(roll + dr, pitch + dp, yaw + dy, qm));
    qm = quat_align_sign(qm, q0);
    return relative_quaternion_observation(q0, qm);
  };

  arma::mat::fixed<3, 3> M_fd;
  M_fd.zeros();
  for (int j = 0; j < 3; ++j) {
    double d[3] = {0, 0, 0};
    d[j] = kFdEps;
    M_fd.col(j) =
      (z_of(d[0], d[1], d[2]) - z_of(-d[0], -d[1], -d[2])) / (2.0 * kFdEps);
  }
  g_max_M_fd = max_abs_mat(M, M_fd);
  EXPECT_LT(g_max_M_fd, 5e-6);  // Euler→local; slightly looser than pure T

  arma::mat::fixed<3, 3> Rrpy;
  Rrpy.zeros();
  Rrpy(0, 0) = 0.01;
  Rrpy(1, 1) = 0.04;
  Rrpy(2, 2) = 0.09;
  Rrpy(0, 2) = Rrpy(2, 0) = 0.005;
  arma::mat::fixed<3, 3> Rth;
  ASSERT_TRUE(
    local_angular_covariance_from_ros_rpy(roll, pitch, yaw, Rrpy, Rth));
  EXPECT_LT(max_abs_mat(Rth, M * Rrpy * M.t()), 1e-14);

  // Identity RPY: M≈I so R_theta≈R_rpy
  arma::mat::fixed<3, 3> R0;
  ASSERT_TRUE(local_angular_covariance_from_ros_rpy(0, 0, 0, Rrpy, R0));
  EXPECT_LT(max_abs_mat(R0, Rrpy), 1e-14);
}

// Suite name sorts after NamAhrsCompat so compatibility FD maxima are captured.
TEST(NamZReport, MeasuredMaxima)
{
  std::cout << "NAM_A2A5C_MAX_H_FD=" << g_max_H_fd << std::endl;
  std::cout << "NAM_A2A5C_MAX_T_FD=" << g_max_T_fd << std::endl;
  std::cout << "NAM_A2A5C_MAX_M_FD=" << g_max_M_fd << std::endl;
  std::cout << "NAM_A2A5C_NEG_CTRL=" << g_neg_ctrl << std::endl;
  std::cout << "NAM_A2A5C_MAX_STATE=" << g_max_state << std::endl;
  std::cout << "NAM_A2A5C_MAX_COV=" << g_max_cov << std::endl;
  std::cout << "NAM_A2A5C_MAX_Q_NORM=" << g_max_q_norm << std::endl;
  std::cout << "NAM_A2A5C_MAX_RADIAL=" << g_max_radial << std::endl;
  std::cout << "NAM_A2A5C_MIN_EIG=" << g_min_eig << std::endl;
  std::cout << "NAM_A2A5C_MC_REL=" << g_mc_rel << std::endl;
  EXPECT_GE(g_max_H_fd, 0.0);
  EXPECT_GT(g_max_M_fd, 0.0);
}
