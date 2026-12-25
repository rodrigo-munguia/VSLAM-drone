/**
 * LSLAM-QUAT-A4: nav→body attitude observation, H FD, normalize, aux hooks.
 */

#include <cmath>
#include <iostream>
#include <random>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>

#include "../../common/Transforms/Euler_to_Ra2b.hpp"
#include "../../common/Transforms/quaternion_math.hpp"
#include "attitude_representation.hpp"
#include "ekf.hpp"
#include "ekf_quat_attitude.hpp"
#include "ekf_quat_prediction.hpp"
#include "localslam_types.hpp"
#include "parameters.hpp"

using common::quat_align_sign;
using common::quat_conjugate;
using common::quat_exp_map;
using common::quat_identity;
using common::quat_multiply;
using common::quat_normalize;
using common::rotation_matrix_body_to_nav;
using common::rotation_matrix_to_quaternion;
using localslam::attitude_observation_jacobian_nav_to_body;
using localslam::build_attitude_R_theta_from_euler_sigmas;
using localslam::kAttitudeSignAmbiguityTol;
using localslam::kQuaternionEstimationReady;
using localslam::normalize_quaternion_state_covariance;
using localslam::predicted_attitude_observation_nav_to_body;
using localslam::prepare_aligned_attitude_measurement;
using localslam::relative_quaternion_observation_nav_to_body;
using localslam::transform_attitude_observation_covariance;

namespace
{

constexpr double kFdTol = 5e-7;
constexpr double kRotTol = 1e-10;

double max_abs_diff(const arma::mat & A, const arma::mat & B)
{
  return arma::abs(A - B).max();
}

arma::mat::fixed<3, 3> euler_Rn2r(double r, double p, double y)
{
  double M[9];
  Euler_to_Ra2b_colum_major(r, p, y, M);
  return arma::mat::fixed<3, 3>(M);
}

arma::vec::fixed<4> quat_from_euler(double r, double p, double y)
{
  arma::vec::fixed<4> q;
  EXPECT_TRUE(rotation_matrix_to_quaternion(euler_Rn2r(r, p, y), q));
  return q;
}

parameters make_par()
{
  parameters par{};
  par.Robot_state_size = 13;
  par.Prediction_model = "noise_driven";
  par.Attitude_representation = "euler";
  par.Sigma_att_update = 1e-4;
  par.Sigma_att_yaw_update = 2e-4;
  par.Sigma_alt_update = 0.1;
  par.Sigma_spd_update = 0.001;
  par.Sigma_position_update_xy = 1.0;
  par.Tau_r = 1.0;
  par.Tau_p = 100.0;
  par.Sigma_w = 0.001;
  par.Sigma_a = 1.0;
  par.Alt_h_2_d = 1;
  return par;
}

arma::vec make_state(
  const arma::vec::fixed<4> & q,
  const arma::vec::fixed<3> & w,
  const arma::vec::fixed<3> & p,
  const arma::vec::fixed<3> & v,
  int n_lm = 0)
{
  arma::vec x(13 + 3 * n_lm, arma::fill::zeros);
  x.subvec(0, 3) = q;
  x.subvec(4, 6) = w;
  x.subvec(7, 9) = p;
  x.subvec(10, 12) = v;
  for (int i = 0; i < n_lm; ++i) {
    x(13 + 3 * i) = 5.0 + i;
    x(14 + 3 * i) = 6.0 + i;
    x(15 + 3 * i) = 7.0 + i;
  }
  return x;
}

arma::mat make_psd(int n, unsigned seed)
{
  std::mt19937 rng(seed);
  std::normal_distribution<double> nd(0.0, 0.5);
  arma::mat A(n, n);
  for (int i = 0; i < n; ++i) {
    for (int j = 0; j < n; ++j) {
      A(i, j) = nd(rng);
    }
  }
  return A * A.t() + 1e-4 * arma::eye(n, n);
}

bool fd_H(
  const arma::vec::fixed<4> & q,
  const arma::vec::fixed<4> & q_ref,
  double eps,
  arma::mat::fixed<3, 4> & H_fd)
{
  H_fd.zeros();
  arma::vec::fixed<3> h0;
  if (!predicted_attitude_observation_nav_to_body(q, q_ref, h0)) {
    return false;
  }
  for (int j = 0; j < 4; ++j) {
    arma::vec::fixed<4> qp = q;
    arma::vec::fixed<4> qm = q;
    qp(j) += eps;
    qm(j) -= eps;
    arma::vec::fixed<3> hp, hm;
    if (!predicted_attitude_observation_nav_to_body(qp, q_ref, hp) ||
        !predicted_attitude_observation_nav_to_body(qm, q_ref, hm)) {
      return false;
    }
    H_fd.col(j) = (hp - hm) / (2.0 * eps);
  }
  return true;
}

}  // namespace

TEST(QuatA4Observation, IdentityGivesZeroInnovation)
{
  const auto q = quat_identity();
  arma::vec::fixed<4> qa;
  ASSERT_TRUE(prepare_aligned_attitude_measurement(q, q, qa));
  const auto z = relative_quaternion_observation_nav_to_body(q, qa);
  arma::vec::fixed<3> h;
  ASSERT_TRUE(predicted_attitude_observation_nav_to_body(q, q, h));
  EXPECT_LT(arma::norm(z), 1e-14);
  EXPECT_LT(arma::norm(h), 1e-14);
  EXPECT_LT(arma::norm(z - h), 1e-14);
}

TEST(QuatA4Observation, RejectsAmbiguousSign)
{
  arma::vec::fixed<4> q_ref = quat_identity();
  arma::vec::fixed<4> q_meas;
  // Approximately 180° about x: q ≈ [0,1,0,0]
  ASSERT_TRUE(quat_exp_map(arma::vec::fixed<3>({M_PI, 0, 0}), q_meas));
  // Force near-orthogonal: use pure vector quat
  q_meas = {0, 1, 0, 0};
  arma::vec::fixed<4> qa;
  EXPECT_FALSE(prepare_aligned_attitude_measurement(q_meas, q_ref, qa));
  (void)kAttitudeSignAmbiguityTol;
}

TEST(QuatA4Jacobian, FiniteDifferences)
{
  const struct {
    const char * name;
    double r, p, y;
  } cases[] = {
    {"id", 0, 0, 0},
    {"rpy", 0.3, -0.2, 0.5},
    {"fw_bank", 0.55, 0.08, -0.4},
    {"near_sing", 0.1, 1.48, 0.2},
    {"hover", 0.05, -0.03, 1.1},
  };

  double global_max = 0.0;
  int n = 0;
  for (const auto & c : cases) {
    const auto q = quat_from_euler(c.r, c.p, c.y);
    // Small innovation: rotate q slightly for state; ref = q (h=0), meas elsewhere
    // Jac of h(q; q_ref) with q_ref = q fixed: evaluate at q.
    arma::vec x = make_state(q, {0, 0, 0}, {0, 0, 0}, {0, 0, 0});
    arma::mat H;
    ASSERT_TRUE(attitude_observation_jacobian_nav_to_body(x, q, H)) << c.name;
    arma::mat::fixed<3, 4> H_fd;
    ASSERT_TRUE(fd_H(q, q, 1e-6, H_fd)) << c.name;
    const double e = max_abs_diff(H.cols(0, 3), H_fd);
    global_max = std::max(global_max, e);
    EXPECT_LT(e, kFdTol) << c.name;
    EXPECT_LT(arma::abs(H.cols(4, H.n_cols - 1)).max(), 1e-15) << c.name;
    ++n;
  }

  std::mt19937 rng(42);
  std::normal_distribution<double> nd(0.0, 0.4);
  for (int i = 0; i < 15; ++i) {
    arma::vec::fixed<3> phi({nd(rng), nd(rng), nd(rng)});
    if (arma::norm(phi) > 1.5) {
      phi *= 1.5 / arma::norm(phi);
    }
    arma::vec::fixed<4> q;
    ASSERT_TRUE(quat_exp_map(phi, q));
    // Convert Exp (body→nav math) to LS nav→body storage: R(q_bn)=Rn2r form
    // already equals Euler_to_Ra2b, so Exp quaternions are valid LS q.
    arma::vec x = make_state(q, {0, 0, 0}, {0, 0, 0}, {0, 0, 0});
    arma::mat H;
    ASSERT_TRUE(attitude_observation_jacobian_nav_to_body(x, q, H));
    arma::mat::fixed<3, 4> H_fd;
    ASSERT_TRUE(fd_H(q, q, 1e-6, H_fd));
    const double e = max_abs_diff(H.cols(0, 3), H_fd);
    global_max = std::max(global_max, e);
    EXPECT_LT(e, kFdTol);
    ++n;
  }

  // Negative control: wrong multiply order (NAM left form) fails FD of LS h
  {
    const auto q = quat_from_euler(0.2, -0.1, 0.4);
    arma::vec x = make_state(q, {0, 0, 0}, {0, 0, 0}, {0, 0, 0});
    arma::mat H_ls;
    ASSERT_TRUE(attitude_observation_jacobian_nav_to_body(x, q, H_ls));
    // Fake NAM-style H = 2 E L(conj) Jn
    arma::mat::fixed<4, 4> Jn;
    ASSERT_TRUE(common::quat_normalize_jacobian(q, Jn));
    const arma::mat::fixed<3, 4> H_wrong =
      2.0 * localslam::attitude_vector_selector() *
      common::quat_left_multiply_matrix(quat_conjugate(q)) * Jn;
    arma::mat::fixed<3, 4> H_fd;
    ASSERT_TRUE(fd_H(q, q, 1e-6, H_fd));
    EXPECT_LT(max_abs_diff(H_ls.cols(0, 3), H_fd), kFdTol);
    EXPECT_GT(max_abs_diff(H_wrong, H_fd), 1e-3);
  }

  std::cout << "LSLAM_QUAT_A4_H_CASES=" << n
            << " MAX_ABS_ERR=" << global_max << std::endl;
  EXPECT_GE(n, 20);
}

TEST(QuatA4NamEquivalence, ConjugationMapsObservations)
{
  // q_LS = conj(q_NAM). NAM z = 2E(conj(q_ref_N)⊗q_meas_N).
  // With conjugation, NAM z ≈ − z_LS for matched attitudes.
  const auto q_ls_ref = quat_from_euler(0.25, -0.1, 0.4);
  arma::vec::fixed<4> dq;
  ASSERT_TRUE(quat_exp_map(arma::vec::fixed<3>({-0.05, 0.02, 0.03}), dq));
  // Left composition for LS: q_meas = dq ⊗ q_ref
  const auto q_ls_meas = quat_multiply(dq, q_ls_ref);

  const arma::vec::fixed<4> q_nam_ref = quat_conjugate(q_ls_ref);
  const arma::vec::fixed<4> q_nam_meas = quat_conjugate(q_ls_meas);

  arma::vec::fixed<4> q_ls_aligned;
  ASSERT_TRUE(prepare_aligned_attitude_measurement(
    q_ls_meas, q_ls_ref, q_ls_aligned));
  const auto z_ls =
    relative_quaternion_observation_nav_to_body(q_ls_ref, q_ls_aligned);

  // NAM relative (inline, no nam package dependency)
  arma::vec::fixed<4> q_nam_n;
  ASSERT_TRUE(quat_normalize(q_nam_meas, q_nam_n));
  const arma::vec::fixed<4> q_nam_aligned = quat_align_sign(q_nam_n, q_nam_ref);
  const arma::vec::fixed<4> q_rel_nam =
    quat_multiply(quat_conjugate(q_nam_ref), q_nam_aligned);
  const arma::vec::fixed<3> z_nam(
    {2.0 * q_rel_nam(1), 2.0 * q_rel_nam(2), 2.0 * q_rel_nam(3)});

  EXPECT_LT(arma::norm(z_nam + z_ls), 1e-10);

  // R_theta transform at identity-ish: both ≈ R_theta
  arma::mat::fixed<3, 3> R_theta;
  ASSERT_TRUE(build_attitude_R_theta_from_euler_sigmas(1e-4, 2e-4, R_theta));
  arma::mat::fixed<3, 3> R_ls;
  ASSERT_TRUE(transform_attitude_observation_covariance(
    q_ls_ref, q_ls_aligned, R_theta, R_ls));
  EXPECT_TRUE(R_ls.is_sympd() || arma::all(arma::eig_sym(R_ls) > -1e-14));
  EXPECT_LT(max_abs_diff(R_ls, R_ls.t()), 1e-15);
}

TEST(QuatA4Correction, DenseReferenceAndNormalize)
{
  parameters par = make_par();
  const auto q = quat_from_euler(0.2, -0.15, 0.3);
  arma::vec x0 = make_state(q, {0.1, 0, 0}, {1, 2, 3}, {0.5, 0, 0}, 2);
  arma::mat P0 = make_psd(static_cast<int>(x0.n_elem), 7);
  P0(0, 13) = P0(13, 0) = 0.01;
  P0(1, 7) = P0(7, 1) = 0.02;

  // Measured attitude: small left increment
  arma::vec::fixed<4> dq;
  ASSERT_TRUE(quat_exp_map(arma::vec::fixed<3>({-0.04, 0.01, 0.02}), dq));
  const auto q_meas = quat_multiply(dq, q);
  arma::mat::fixed<3, 3> Rn2r;
  ASSERT_TRUE(rotation_matrix_body_to_nav(q_meas, Rn2r));
  double roll, pitch, yaw;
  double M[9];
  for (int i = 0; i < 9; ++i) {
    M[i] = Rn2r(i % 3, i / 3);
  }
  Ra2b_to_Euler_colum_major(roll, pitch, yaw, M);

  ATT att{};
  att.roll = roll;
  att.pitch = pitch;
  att.yaw = yaw;

  EKF ekf(par);
  ekf.test_assign_full_state(x0, P0);
  ekf.test_enable_quaternion_correction_hooks();
  ASSERT_TRUE(ekf.test_invoke_quat_nav_to_body_attitude_update(att));

  arma::vec x1;
  arma::mat P1;
  ekf.test_copy_full_state(x1, P1);
  EXPECT_NEAR(arma::norm(arma::vec(x1.subvec(0, 3))), 1.0, 1e-12);
  EXPECT_LT(max_abs_diff(P1, P1.t()), 1e-12);
  // Radial null
  EXPECT_LT(arma::norm(arma::vec(P1.submat(0, 0, 3, 3) * x1.subvec(0, 3))), 1e-8);
  // Landmarks block transformed only via cross terms; P_rr for lm×lm
  // is not identity-copied after full K update — only normalize preserves
  // remaining after Jn on q rows. Check finite PSD-ish.
  EXPECT_TRUE(P1.is_finite());
  EXPECT_TRUE(x1.is_finite());

  // Independent dense reference using the same Euler→Rn2r→q path as production
  // (not the pre-Euler synthetic q_meas), so measurement matches exactly.
  double Ra2b[9];
  Euler_to_Ra2b_colum_major(roll, pitch, yaw, Ra2b);
  arma::vec::fixed<4> q_meas_prod;
  ASSERT_TRUE(rotation_matrix_to_quaternion(arma::mat::fixed<3, 3>(Ra2b), q_meas_prod));
  arma::vec::fixed<4> q_aligned;
  ASSERT_TRUE(prepare_aligned_attitude_measurement(q_meas_prod, q, q_aligned));
  arma::mat::fixed<3, 3> R_theta, R_obs;
  ASSERT_TRUE(build_attitude_R_theta_from_euler_sigmas(
    par.Sigma_att_update, par.Sigma_att_yaw_update, R_theta));
  ASSERT_TRUE(transform_attitude_observation_covariance(
    q, q_aligned, R_theta, R_obs));
  arma::mat H;
  ASSERT_TRUE(attitude_observation_jacobian_nav_to_body(x0, q, H));
  const auto z = relative_quaternion_observation_nav_to_body(q, q_aligned);
  arma::vec::fixed<3> h;
  ASSERT_TRUE(predicted_attitude_observation_nav_to_body(q, q, h));
  arma::mat H_P = H * P0;
  arma::mat S = H_P * H.t() + R_obs;
  arma::mat K = P0 * H.t() * arma::inv(S);
  arma::vec x_ref = x0 + K * (z - h);
  arma::mat P_ref = P0 - K * H_P;
  ASSERT_TRUE(normalize_quaternion_state_covariance(x_ref, P_ref));
  // Euler↔DCM↔q round-trip and inv(S) leave ~1e-9 residuals; 1e-7 is tight.
  EXPECT_LT(max_abs_diff(P1, P_ref), 1e-7);
  EXPECT_LT(arma::norm(x1 - x_ref), 1e-7);

  std::cout << "LSLAM_QUAT_A4_CORR_REF_ERR=" << max_abs_diff(P1, P_ref)
            << std::endl;
}

TEST(QuatA4AuxNormalize, AltitudeMovesQuaternion)
{
  parameters par = make_par();
  const auto q = quat_from_euler(0.1, 0.05, -0.2);
  arma::vec x0 = make_state(q, {0, 0, 0}, {0, 0, 10}, {0, 0, 0}, 1);
  arma::mat P0 = make_psd(static_cast<int>(x0.n_elem), 11);
  // Correlate q with altitude z=x(9)
  P0(0, 9) = P0(9, 0) = 0.05;
  P0(1, 9) = P0(9, 1) = -0.02;

  EKF ekf(par);
  ekf.test_assign_full_state(x0, P0);
  ekf.test_enable_quaternion_correction_hooks();

  ALT alt{};
  alt.altitude = 12.0;  // with home latch first call
  // First call latches home and still fuses (z_rel=0). Call twice.
  (void)ekf.test_invoke_altitude_update(alt);
  alt.altitude = 12.5;
  (void)ekf.test_invoke_altitude_update(alt);

  arma::vec x1;
  arma::mat P1;
  ekf.test_copy_full_state(x1, P1);
  EXPECT_NEAR(arma::norm(arma::vec(x1.subvec(0, 3))), 1.0, 1e-12);
  // Quaternion should have moved from prior (cross-cov)
  EXPECT_GT(arma::norm(x1.subvec(0, 3) - q), 1e-8);
  EXPECT_LT(arma::norm(arma::vec(P1.submat(0, 0, 3, 3) * x1.subvec(0, 3))), 1e-8);
}

TEST(QuatA4AuxNormalize, EulerModeUnchanged)
{
  parameters par = make_par();
  arma::vec::fixed<13> x;
  x.zeros();
  x(1) = 0.1;
  x(2) = -0.05;
  x(3) = 0.2;
  x(9) = 5.0;
  arma::mat::fixed<13, 13> P;
  P.eye();
  P(1, 9) = P(9, 1) = 0.01;

  EKF ekf(par);
  // Euler session via system path not required — corrections_active false
  ekf.test_assign_robot_state(x, P);
  ALT alt{};
  alt.altitude = 5.0;
  (void)ekf.test_invoke_altitude_update(alt);
  alt.altitude = 5.5;
  (void)ekf.test_invoke_altitude_update(alt);
  arma::vec x1;
  arma::mat P1;
  ekf.test_copy_full_state(x1, P1);
  // Index 0 unused remains ~0 (not quaternion)
  EXPECT_NEAR(x1(0), 0.0, 1e-15);
}

TEST(QuatA4Repeated, PredictThenAttitude)
{
  parameters par = make_par();
  const auto q = quat_from_euler(0.15, -0.08, 0.25);
  arma::vec x0 = make_state(q, {0.2, -0.05, 0.1}, {0, 0, 0}, {1, 0, 0});
  arma::mat P0 = make_psd(13, 3);

  EKF ekf(par);
  ekf.test_assign_full_state(x0, P0);
  ekf.test_enable_quaternion_correction_hooks();

  for (int k = 0; k < 10; ++k) {
    ASSERT_TRUE(ekf.test_invoke_quat_nav_to_body_prediction(0.02));
    ATT att{};
    arma::vec xcur;
    arma::mat Pcur;
    ekf.test_copy_full_state(xcur, Pcur);
    arma::mat::fixed<3, 3> R;
    ASSERT_TRUE(rotation_matrix_body_to_nav(xcur.subvec(0, 3), R));
    // Measure slightly perturbed attitude
    arma::vec::fixed<4> dq;
    ASSERT_TRUE(quat_exp_map(arma::vec::fixed<3>({0.01, 0, -0.005}), dq));
    const auto qm = quat_multiply(dq, arma::vec::fixed<4>(xcur.subvec(0, 3)));
    arma::mat::fixed<3, 3> Rm;
    ASSERT_TRUE(rotation_matrix_body_to_nav(qm, Rm));
    double roll, pitch, yaw;
    double M[9];
    for (int i = 0; i < 9; ++i) {
      M[i] = Rm(i % 3, i / 3);
    }
    Ra2b_to_Euler_colum_major(roll, pitch, yaw, M);
    att.roll = roll;
    att.pitch = pitch;
    att.yaw = yaw;
    ASSERT_TRUE(ekf.test_invoke_quat_nav_to_body_attitude_update(att));
  }
  arma::vec xf;
  arma::mat Pf;
  ekf.test_copy_full_state(xf, Pf);
  EXPECT_TRUE(xf.is_finite());
  EXPECT_TRUE(Pf.is_finite());
  EXPECT_NEAR(arma::norm(arma::vec(xf.subvec(0, 3))), 1.0, 1e-10);
}

TEST(QuatA4Integration, GateOpenAllowsQuaternionConfig)
{
  EXPECT_TRUE(kQuaternionEstimationReady);
  parameters par = make_par();
  par.Attitude_representation = "quaternion";
  EXPECT_NO_THROW(
    localslam::validate_attitude_representation_configuration(par));
}

TEST(QuatA4Noise, PreservesSigmaNumerics)
{
  arma::mat::fixed<3, 3> R;
  ASSERT_TRUE(build_attitude_R_theta_from_euler_sigmas(1e-4, 2e-4, R));
  EXPECT_NEAR(R(0, 0), 1e-8, 1e-20);
  EXPECT_NEAR(R(1, 1), 1e-8, 1e-20);
  EXPECT_NEAR(R(2, 2), 4e-8, 1e-20);
}
