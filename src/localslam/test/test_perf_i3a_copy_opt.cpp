/**
 * LSLAM-PERF-I3a: quaternion covariance normalization + prediction rollback
 * numerical equivalence and failure atomicity.
 */

#include <cmath>
#include <limits>
#include <random>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "../../common/Transforms/Euler_to_Ra2b.hpp"
#include "../../common/Transforms/quaternion_math.hpp"
#include "ekf.hpp"
#include "ekf_quat_attitude.hpp"
#include "localslam_types.hpp"
#include "parameters.hpp"
#include "timestamp.hpp"

using common::quat_normalize;
using common::quat_normalize_jacobian;
using common::rotation_matrix_to_quaternion;
using localslam::normalize_quaternion_state_covariance;

namespace
{

double max_abs_diff(const arma::mat & A, const arma::mat & B)
{
  return arma::abs(A - B).max();
}

double max_abs_diff_vec(const arma::vec & a, const arma::vec & b)
{
  return arma::abs(a - b).max();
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

parameters make_par(const char * attitude)
{
  parameters par{};
  par.Robot_state_size = 13;
  par.Attitude_update = true;
  par.Altitude_update = true;
  par.Speed_update = true;
  par.Rangetobase_update = true;
  par.Visual_update = true;
  par.Prediction_model = "noise_driven";
  par.Attitude_representation = attitude;
  par.Pred_dt_max = 0.05;
  par.Pred_meas_max_gap_s = 60.0;
  par.Max_freq_output = 100;
  par.Sigma_w = 0.05;
  par.Sigma_a = 0.5;
  par.Sigma_att_update = 0.01;
  par.Sigma_att_yaw_update = 0.02;
  par.Sigma_alt_update = 0.5;
  par.Sigma_spd_update = 0.2;
  par.Sigma_range_update = 1.0;
  par.Tau_r = 0.5;
  par.Tau_p = 1.0e12;
  par.Mono_cam_cc_u = 320.0;
  par.Mono_cam_cc_v = 240.0;
  par.Mono_cam_fc_u = 500.0;
  par.Mono_cam_fc_v = 500.0;
  par.Alt_h_2_d = 1;
  return par;
}

arma::vec make_state(
  const arma::vec::fixed<4> & q,
  const arma::vec::fixed<3> & w,
  const arma::vec::fixed<3> & p,
  const arma::vec::fixed<3> & v,
  int n_lm)
{
  arma::vec x(13 + 3 * n_lm, arma::fill::zeros);
  x.subvec(0, 3) = q;
  x.subvec(4, 6) = w;
  x.subvec(7, 9) = p;
  x.subvec(10, 12) = v;
  for (int i = 0; i < n_lm; ++i) {
    x(13 + 3 * i) = 5.0 + i;
    x(14 + 3 * i) = -2.0 - 0.1 * i;
    x(15 + 3 * i) = 1.5 + 0.05 * i;
  }
  return x;
}

arma::mat make_psd(int n, unsigned seed)
{
  std::mt19937 rng(seed);
  std::normal_distribution<double> nd(0.0, 0.4);
  arma::mat A(n, n);
  for (int i = 0; i < n; ++i) {
    for (int j = 0; j < n; ++j) {
      A(i, j) = nd(rng);
    }
  }
  return A * A.t() + 1e-3 * arma::eye(n, n);
}

/** Dense reference: T = blkdiag(Jn, I), P' = T P Tᵀ. */
bool dense_normalize_reference(arma::vec & x, arma::mat & P)
{
  if (x.n_elem < 4 || P.n_rows != x.n_elem || P.n_cols != x.n_elem) {
    return false;
  }
  const arma::vec::fixed<4> q = x.subvec(0, 3);
  arma::mat::fixed<4, 4> Jn;
  if (!quat_normalize_jacobian(q, Jn)) {
    return false;
  }
  arma::vec::fixed<4> qn;
  if (!quat_normalize(q, qn)) {
    return false;
  }
  const arma::uword n = x.n_elem;
  arma::mat T = arma::eye(n, n);
  T(arma::span(0, 3), arma::span(0, 3)) = Jn;
  P = T * P * T.t();
  x.subvec(0, 3) = qn;
  return true;
}

/** Pre-I3a production form (full copy + Psq := (Jn Pqs)ᵀ). */
bool normalize_legacy_full_copy(arma::vec & x, arma::mat & P)
{
  if (static_cast<int>(x.n_elem) < 4) {
    return false;
  }
  if (P.n_rows != P.n_cols || P.n_rows != x.n_elem) {
    return false;
  }
  if (!x.is_finite() || !P.is_finite()) {
    return false;
  }
  const arma::vec::fixed<4> q_orig = x.subvec(0, 3);
  arma::mat::fixed<4, 4> Jq;
  if (!quat_normalize_jacobian(q_orig, Jq)) {
    return false;
  }
  arma::vec::fixed<4> q_unit;
  if (!quat_normalize(q_orig, q_unit)) {
    return false;
  }
  const arma::uword n = x.n_elem;
  arma::mat P_new = P;
  P_new(arma::span(0, 3), arma::span(0, 3)) =
    Jq * P(arma::span(0, 3), arma::span(0, 3)) * Jq.t();
  if (n > 4) {
    const arma::mat P_qr_new = Jq * P(arma::span(0, 3), arma::span(4, n - 1));
    P_new(arma::span(0, 3), arma::span(4, n - 1)) = P_qr_new;
    P_new(arma::span(4, n - 1), arma::span(0, 3)) = P_qr_new.t();
  }
  x.subvec(0, 3) = q_unit;
  P = P_new;
  return true;
}

DATA attitude_packet(int64_t ns, float r, float p, float y)
{
  DATA d;
  d.data_type = "attitude";
  d.time_ns = TimestampNs{ns, true};
  d.att.time_ns = d.time_ns;
  d.att.roll = r;
  d.att.pitch = p;
  d.att.yaw = y;
  return d;
}

}  // namespace

TEST(PerfI3aNormalize, DenseReferenceAndLegacySymmetric)
{
  const int Ns[] = {0, 3, 25, 80};
  for (int n_lm : Ns) {
    for (unsigned seed : {7u, 99u, 1234u}) {
      auto q = quat_from_euler(0.12, -0.08, 0.4);
      q *= 1.13;  // non-unit input
      arma::vec x0 = make_state(q, {0.01, -0.02, 0.03}, {1, 2, 3}, {0.5, 0, 0}, n_lm);
      arma::mat P0 = make_psd(static_cast<int>(x0.n_elem), seed);
      // Anisotropic quat block + landmark correlations.
      P0(arma::span(0, 3), arma::span(0, 3)) *= 2.0;
      P0(0, 0) += 0.05;
      if (n_lm > 0) {
        P0(0, 13) = P0(13, 0) = 0.02;
        P0(2, 15) = P0(15, 2) = -0.01;
      }

      arma::vec x_prod = x0;
      arma::mat P_prod = P0;
      arma::vec x_ref = x0;
      arma::mat P_ref = P0;
      arma::vec x_leg = x0;
      arma::mat P_leg = P0;
      arma::mat Pss_before;
      if (x0.n_elem > 4) {
        Pss_before = P0(arma::span(4, x0.n_elem - 1), arma::span(4, x0.n_elem - 1));
      }

      ASSERT_TRUE(normalize_quaternion_state_covariance(x_prod, P_prod));
      ASSERT_TRUE(dense_normalize_reference(x_ref, P_ref));
      ASSERT_TRUE(normalize_legacy_full_copy(x_leg, P_leg));

      EXPECT_NEAR(arma::norm(x_prod.subvec(0, 3)), 1.0, 1e-14);
      EXPECT_LT(max_abs_diff_vec(x_prod, x_ref), 1e-12);
      EXPECT_LT(max_abs_diff(P_prod, P_ref), 1e-11);
      // Symmetric PSD priors: independent cross-blocks match legacy .t() form.
      EXPECT_LT(max_abs_diff(P_prod, P_leg), 1e-11);
      EXPECT_LT(max_abs_diff_vec(x_prod, x_leg), 1e-12);
      if (x0.n_elem > 4) {
        EXPECT_EQ(
          max_abs_diff(
            P_prod(arma::span(4, x0.n_elem - 1), arma::span(4, x0.n_elem - 1)),
            Pss_before),
          0.0);
      }
    }
  }
}

TEST(PerfI3aNormalize, AsymmetricCrossBlocksMatchDense)
{
  auto q = quat_from_euler(0.05, 0.1, -0.2);
  q *= 0.91;
  arma::vec x0 = make_state(q, {0, 0, 0}, {0, 0, 1}, {0, 0, 0}, 2);
  arma::mat P0 = make_psd(static_cast<int>(x0.n_elem), 55);
  // Break symmetry on quaternion cross-blocks only.
  P0(0, 10) = 0.07;
  P0(10, 0) = -0.02;
  P0(1, 14) = 0.04;
  P0(14, 1) = 0.01;

  arma::vec x_prod = x0;
  arma::mat P_prod = P0;
  arma::vec x_ref = x0;
  arma::mat P_ref = P0;
  ASSERT_TRUE(normalize_quaternion_state_covariance(x_prod, P_prod));
  ASSERT_TRUE(dense_normalize_reference(x_ref, P_ref));
  EXPECT_LT(max_abs_diff(P_prod, P_ref), 1e-11);
  // Remaining-state block exact.
  EXPECT_EQ(
    max_abs_diff(
      P_prod(arma::span(4, x0.n_elem - 1), arma::span(4, x0.n_elem - 1)),
      P0(arma::span(4, x0.n_elem - 1), arma::span(4, x0.n_elem - 1))),
    0.0);
}

TEST(PerfI3aNormalize, SignAndRepeated)
{
  auto q = quat_from_euler(-0.3, 0.2, 1.1);
  q = -q * 1.05;
  arma::vec x0 = make_state(q, {0, 0, 0}, {0, 0, 0}, {0, 0, 0}, 1);
  arma::mat P0 = make_psd(static_cast<int>(x0.n_elem), 3);
  arma::vec x = x0;
  arma::mat P = P0;
  ASSERT_TRUE(normalize_quaternion_state_covariance(x, P));
  arma::vec x2 = x;
  arma::mat P2 = P;
  ASSERT_TRUE(normalize_quaternion_state_covariance(x2, P2));
  EXPECT_NEAR(arma::norm(x2.subvec(0, 3)), 1.0, 1e-14);
  EXPECT_LT(max_abs_diff(P2, P), 1e-10);
}

TEST(PerfI3aNormalize, FailureAtomicity)
{
  auto q = quat_from_euler(0.1, 0.0, 0.0);
  arma::vec x0 = make_state(q, {0, 0, 0}, {1, 0, 0}, {0, 0, 0}, 4);
  arma::mat P0 = make_psd(static_cast<int>(x0.n_elem), 11);

  // Near-zero quaternion (caller mutation preserved; normalize must not commit).
  {
    arma::vec x = x0;
    arma::mat P = P0;
    x.subvec(0, 3).zeros();
    const arma::vec x_mut = x;
    EXPECT_FALSE(normalize_quaternion_state_covariance(x, P));
    EXPECT_EQ(max_abs_diff_vec(x, x_mut), 0.0);
    EXPECT_EQ(max_abs_diff(P, P0), 0.0);
  }
  // Nonfinite quaternion.
  {
    arma::vec x = x0;
    arma::mat P = P0;
    x(1) = std::numeric_limits<double>::quiet_NaN();
    const arma::vec x_mut = x;
    EXPECT_FALSE(normalize_quaternion_state_covariance(x, P));
    EXPECT_TRUE(std::isnan(x(1)));
    EXPECT_EQ(max_abs_diff_vec(x, x_mut), 0.0);
    EXPECT_EQ(max_abs_diff(P, P0), 0.0);
  }
  // Nonfinite entry in mathematically untouched Pss — still rejected by full scan.
  {
    arma::vec x = x0;
    arma::mat P = P0;
    P(20, 21) = std::numeric_limits<double>::infinity();
    EXPECT_FALSE(normalize_quaternion_state_covariance(x, P));
    EXPECT_EQ(max_abs_diff_vec(x, x0), 0.0);
    EXPECT_TRUE(!P.is_finite());
    EXPECT_TRUE(std::isinf(P(20, 21)));
  }
  // Dimension mismatch.
  {
    arma::vec x = x0;
    arma::mat P = P0;
    P = arma::mat(10, 10, arma::fill::eye);
    EXPECT_FALSE(normalize_quaternion_state_covariance(x, P));
    EXPECT_EQ(max_abs_diff_vec(x, x0), 0.0);
  }
}

TEST(PerfI3aPrediction, WriteSetLeavesLandmarksUntouched)
{
  for (const char * att : {"euler", "quaternion"}) {
    parameters par = make_par(att);
    EKF ekf(par);
    auto q = quat_from_euler(0.05, -0.02, 0.3);
    arma::vec x0 = make_state(q, {0.01, 0, -0.01}, {2, 3, 4}, {1.0, 0.2, 0}, 6);
    arma::mat P0 = make_psd(static_cast<int>(x0.n_elem), 21);
    const arma::vec lm_before = x0.subvec(13, x0.n_elem - 1);
    const arma::mat Pmm_before =
      P0(arma::span(13, x0.n_elem - 1), arma::span(13, x0.n_elem - 1));
    ekf.test_assign_full_state(x0, P0);
    if (std::string(att) == "quaternion") {
      ekf.test_enable_quaternion_correction_hooks();
      ASSERT_TRUE(ekf.test_invoke_quat_nav_to_body_prediction(0.02));
      ASSERT_TRUE(ekf.test_invoke_quat_nav_to_body_prediction(0.02));
    } else {
      ekf.test_invoke_noise_driven_prediction(0.02);
      ekf.test_invoke_noise_driven_prediction(0.02);
    }
    arma::vec x1;
    arma::mat P1;
    ekf.test_copy_full_state(x1, P1);
    EXPECT_EQ(max_abs_diff_vec(x1.subvec(13, x1.n_elem - 1), lm_before), 0.0);
    EXPECT_EQ(
      max_abs_diff(
        P1(arma::span(13, x1.n_elem - 1), arma::span(13, x1.n_elem - 1)),
        Pmm_before),
      0.0);
  }
}

TEST(PerfI3aPrediction, RollbackAtomicityMultiSubstep)
{
  parameters par = make_par("euler");
  par.Pred_dt_max = 0.02;
  EKF ekf(par);
  auto q = quat_from_euler(0.1, 0.05, -0.4);
  arma::vec x0 = make_state(q, {0.02, -0.01, 0.0}, {5, 1, 2}, {2.0, 0.5, 0}, 10);
  arma::mat P0 = make_psd(static_cast<int>(x0.n_elem), 44);
  // Asymmetric cross so restore must use both Prm and Pmr.
  P0(0, 20) = 0.03;
  P0(20, 0) = -0.015;
  ekf.test_assign_full_state(x0, P0);

  DATA init = attitude_packet(1'000'000'000LL, 0.1f, 0.05f, -0.4f);
  // Use prediction-only path with authoritative time after synthetic latch.
  ekf.system_init(init);
  ekf.latch_authoritative_state_time_after_init(init);
  ekf.test_assign_full_state(x0, P0);

  arma::vec x_snap;
  arma::mat P_snap;
  ekf.test_copy_full_state(x_snap, P_snap);
  const auto t0 = ekf.state_time();

  // Fail after 2 successful substeps of a longer interval.
  ekf.test_set_fail_prediction_after_substeps(2);
  const auto r = ekf.propagate_authoritative_state_to_time(
    TimestampNs{1'000'000'000LL + 100'000'000LL, true});  // 0.1 s → 5 substeps
  EXPECT_TRUE(r.skipped_propagation_failed);
  EXPECT_FALSE(r.executed);
  ekf.test_set_fail_prediction_after_substeps(-1);

  arma::vec x_after;
  arma::mat P_after;
  ekf.test_copy_full_state(x_after, P_after);
  EXPECT_EQ(max_abs_diff_vec(x_after, x_snap), 0.0);
  EXPECT_EQ(max_abs_diff(P_after, P_snap), 0.0);
  EXPECT_EQ(ekf.state_time().ns, t0.ns);

  // Subsequent valid propagation matches a clean estimator.
  EKF ekf_ref(par);
  ekf_ref.system_init(init);
  ekf_ref.latch_authoritative_state_time_after_init(init);
  ekf_ref.test_assign_full_state(x0, P0);
  const auto r_ok = ekf.propagate_authoritative_state_to_time(
    TimestampNs{1'000'000'000LL + 80'000'000LL, true});
  const auto r_ref = ekf_ref.propagate_authoritative_state_to_time(
    TimestampNs{1'000'000'000LL + 80'000'000LL, true});
  ASSERT_TRUE(r_ok.executed);
  ASSERT_TRUE(r_ref.executed);
  arma::vec x_a, x_b;
  arma::mat P_a, P_b;
  ekf.test_copy_full_state(x_a, P_a);
  ekf_ref.test_copy_full_state(x_b, P_b);
  EXPECT_LT(max_abs_diff_vec(x_a, x_b), 1e-12);
  EXPECT_LT(max_abs_diff(P_a, P_b), 1e-12);
  EXPECT_EQ(ekf.state_time().ns, ekf_ref.state_time().ns);
}

TEST(PerfI3aPrediction, FailBeforeFirstSubstep)
{
  parameters par = make_par("quaternion");
  EKF ekf(par);
  DATA init = attitude_packet(0, 0.0f, 0.0f, 0.1f);
  ekf.system_init(init);
  ekf.latch_authoritative_state_time_after_init(init);
  auto q = quat_from_euler(0, 0, 0.1);
  arma::vec x0 = make_state(q, {0, 0, 0}, {0, 0, 1}, {1, 0, 0}, 5);
  arma::mat P0 = make_psd(static_cast<int>(x0.n_elem), 8);
  ekf.test_assign_full_state(x0, P0);
  arma::vec xs;
  arma::mat Ps;
  ekf.test_copy_full_state(xs, Ps);

  ekf.test_set_fail_prediction_after_substeps(0);
  const auto r = ekf.propagate_authoritative_state_to_time(
    TimestampNs{50'000'000LL, true});
  EXPECT_TRUE(r.skipped_propagation_failed);
  ekf.test_set_fail_prediction_after_substeps(-1);

  arma::vec xa;
  arma::mat Pa;
  ekf.test_copy_full_state(xa, Pa);
  EXPECT_EQ(max_abs_diff_vec(xa, xs), 0.0);
  EXPECT_EQ(max_abs_diff(Pa, Ps), 0.0);
  EXPECT_EQ(ekf.state_time().ns, 0);
}

TEST(PerfI3aPrediction, QuatEulerEquivalenceVsDirect)
{
  // Optimized rollback path must not change successful prediction results.
  for (const char * att : {"euler", "quaternion"}) {
    parameters par = make_par(att);
    par.Pred_dt_max = 0.025;
    EKF ekf(par);
    DATA init = attitude_packet(1'000'000'000LL, 0.02f, -0.01f, 0.5f);
    ekf.system_init(init);
    ekf.latch_authoritative_state_time_after_init(init);
    auto q = quat_from_euler(0.02, -0.01, 0.5);
    arma::vec x0 = make_state(q, {0.01, 0, 0}, {10, 0, 2}, {3, 0.5, 0}, 20);
    arma::mat P0 = make_psd(static_cast<int>(x0.n_elem), 77);
    ekf.test_assign_full_state(x0, P0);

    EKF ekf_direct(par);
    ekf_direct.system_init(init);
    ekf_direct.latch_authoritative_state_time_after_init(init);
    ekf_direct.test_assign_full_state(x0, P0);

    const auto r = ekf.propagate_authoritative_state_to_time(
      TimestampNs{1'000'000'000LL + 75'000'000LL, true});
    ASSERT_TRUE(r.executed);
    // Direct substeps without rollback wrapper.
    const int n_sub = static_cast<int>(std::ceil(0.075 / 0.025 - 1e-12));
    for (int i = 0; i < n_sub; ++i) {
      if (std::string(att) == "quaternion") {
        ekf_direct.test_enable_quaternion_correction_hooks();
        ASSERT_TRUE(ekf_direct.test_invoke_quat_nav_to_body_prediction(0.025));
      } else {
        ekf_direct.test_invoke_noise_driven_prediction(0.025);
      }
    }
    arma::vec xa, xb;
    arma::mat Pa, Pb;
    ekf.test_copy_full_state(xa, Pa);
    ekf_direct.test_copy_full_state(xb, Pb);
    EXPECT_LT(max_abs_diff_vec(xa, xb), 1e-11) << att;
    EXPECT_LT(max_abs_diff(Pa, Pb), 1e-11) << att;
  }
}

TEST(PerfI3aIntegration, AttitudeNormalizeBoundary)
{
  parameters par = make_par("euler");
  EKF ekf(par);
  ekf.test_enable_quaternion_correction_hooks();
  auto q = quat_from_euler(0.15, -0.05, 0.25);
  arma::vec x0 = make_state(q, {0, 0, 0}, {0, 0, 5}, {0, 0, 0}, 2);
  arma::mat P0 = make_psd(static_cast<int>(x0.n_elem), 5);
  ekf.test_assign_full_state(x0, P0);
  ATT att{};
  att.roll = 0.16f;
  att.pitch = -0.04f;
  att.yaw = 0.26f;
  ASSERT_TRUE(ekf.test_invoke_quat_nav_to_body_attitude_update(att));
  arma::vec x1;
  arma::mat P1;
  ekf.test_copy_full_state(x1, P1);
  EXPECT_NEAR(arma::norm(x1.subvec(0, 3)), 1.0, 1e-12);
}
