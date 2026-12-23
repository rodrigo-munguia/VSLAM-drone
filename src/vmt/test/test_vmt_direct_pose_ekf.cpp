// Direct-state pose EKF — state, init, prediction (VMT-IMPL-A5a).

#include "camera_calibration.hpp"
#include "camera_extrinsics.hpp"
#include "camera_pose_query.hpp"
#include "direct_pose_ekf.hpp"
#include "map_pose_transform.hpp"
#include "marker_geometry.hpp"
#include "pnp_covariance.hpp"
#include "quat_math.hpp"
#include "rodrigues_quat.hpp"
#include "square_marker_pnp.hpp"

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <string>
#include <vector>

using namespace vmt;

namespace
{

#ifdef VMT_EVIDENCE_DIR
std::string evidence_path(const std::string & name)
{
  return std::string(VMT_EVIDENCE_DIR) + "/" + name;
}
#else
std::string evidence_path(const std::string & name) { return name; }
#endif

Quatd quat_from_axis_angle(const Vec3d & axis, double angle_rad)
{
  const double n =
    std::sqrt(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]);
  const double inv = 1.0 / n;
  const double s = std::sin(0.5 * angle_rad);
  const double c = std::cos(0.5 * angle_rad);
  return Quatd(c, axis[0] * inv * s, axis[1] * inv * s, axis[2] * inv * s);
}

double quat_angle_deg(const Quatd & a, const Quatd & b)
{
  Quatd aa;
  Quatd bb;
  EXPECT_TRUE(quat_normalize(a, aa));
  EXPECT_TRUE(quat_normalize(b, bb));
  bb = quat_align_sign(bb, aa);
  const double dot = std::max(
    -1.0,
    std::min(
      1.0,
      aa[0] * bb[0] + aa[1] * bb[1] + aa[2] * bb[2] + aa[3] * bb[3]));
  return 2.0 * std::acos(dot) * 180.0 / CV_PI;
}

cv::Matx<double, 7, 7> make_rank_deficient_P(const Quatd & q_unit)
{
  // Build SPD in 6-DoF then project with JN so radial null aligns with q.
  cv::Matx<double, 7, 7> A = cv::Matx<double, 7, 7>::zeros();
  A(0, 0) = 0.01;
  A(1, 1) = 0.012;
  A(2, 2) = 0.008;
  A(3, 3) = 0.002;
  A(4, 4) = 0.0025;
  A(5, 5) = 0.0018;
  A(6, 6) = 0.0022;
  A(0, 4) = 0.0004;
  A(1, 5) = -0.0003;
  A(2, 3) = 0.0002;
  cv::Matx<double, 7, 7> P = A * A.t();
  for (int i = 0; i < 7; ++i) {
    P(i, i) += 1e-10;
  }
  Vec3d p_unused(0, 0, 0);
  Vec3d p_out;
  Quatd q_out;
  cv::Matx<double, 7, 7> P_n;
  EXPECT_TRUE(DirectPoseEkf::normalize_state_covariance(
    p_unused, q_unit, P, p_out, q_out, P_n));
  return P_n;
}

double radial_null_norm(const cv::Matx<double, 7, 7> & P, const Quatd & q)
{
  cv::Vec<double, 7> v;
  v(0) = 0;
  v(1) = 0;
  v(2) = 0;
  v(3) = q[0];
  v(4) = q[1];
  v(5) = q[2];
  v(6) = q[3];
  const cv::Vec<double, 7> Pv = P * v;
  double n2 = 0;
  for (int i = 0; i < 7; ++i) {
    n2 += Pv(i) * Pv(i);
  }
  return std::sqrt(n2);
}

bool mat77_psd(const cv::Matx<double, 7, 7> & S, double eig_tol)
{
  const cv::Matx<double, 7, 7> Sym = 0.5 * (S + S.t());
  cv::Mat evals;
  cv::eigen(cv::Mat(Sym), evals);
  for (int i = 0; i < 7; ++i) {
    if (evals.at<double>(i) < -eig_tol) {
      return false;
    }
  }
  return true;
}

void write_mat77_csv(
  const std::string & path,
  const cv::Matx<double, 7, 7> & M,
  const std::string & note)
{
  std::ofstream f(path);
  f << "# " << note << "\n";
  for (int i = 0; i < 7; ++i) {
    for (int j = 0; j < 7; ++j) {
      if (j) {
        f << ",";
      }
      f << std::scientific << M(i, j);
    }
    f << "\n";
  }
}

double frobenius(const cv::Matx<double, 7, 7> & A)
{
  double s = 0;
  for (int i = 0; i < 7; ++i) {
    for (int j = 0; j < 7; ++j) {
      s += A(i, j) * A(i, j);
    }
  }
  return std::sqrt(s);
}

}  // namespace

// ---------------------------------------------------------------------------
// A. State initialization
// ---------------------------------------------------------------------------
TEST(VmtDirectPoseEkf, A_StateInitialization)
{
  const Timestamp stamp = seconds_to_timestamp(1.0);
  const Vec3d p(1.5, -0.2, 0.8);
  const Quatd q = quat_from_axis_angle(Vec3d(0.1, 0.4, 0.2), 0.55);
  const cv::Matx<double, 7, 7> P = make_rank_deficient_P(q);

  DirectPoseEkf ekf;
  ASSERT_EQ(ekf.initialize(stamp, p, q, P), EkfInitStatus::Ok);
  ASSERT_TRUE(ekf.initialized());
  EXPECT_EQ(ekf.state().stamp, stamp);
  EXPECT_NEAR(cv::norm(ekf.state().p - p), 0.0, 1e-12);
  EXPECT_TRUE(quat_is_unit(ekf.state().q));
  EXPECT_LT(quat_angle_deg(ekf.state().q, q), 1e-8);
  EXPECT_LT(radial_null_norm(ekf.state().P, ekf.state().q), 1e-8);

  write_mat77_csv(
    evidence_path("covariance_initial.csv"),
    ekf.state().P,
    "representative initial P after normalization");
}

// ---------------------------------------------------------------------------
// B. Invalid initialization
// ---------------------------------------------------------------------------
TEST(VmtDirectPoseEkf, B_InvalidInitialization)
{
  const Timestamp stamp = seconds_to_timestamp(2.0);
  const Vec3d p(0, 0, 1);
  const Quatd q = quat_identity();
  const cv::Matx<double, 7, 7> P = make_rank_deficient_P(q);

  DirectPoseEkf ekf;
  ASSERT_EQ(ekf.initialize(stamp, p, q, P), EkfInitStatus::Ok);
  const DirectPoseState saved = ekf.state();

  EXPECT_EQ(
    ekf.initialize(stamp, Vec3d(NAN, 0, 0), q, P),
    EkfInitStatus::InvalidPosition);
  EXPECT_EQ(ekf.state().stamp, saved.stamp);
  EXPECT_NEAR(cv::norm(ekf.state().p - saved.p), 0.0, 0.0);

  EXPECT_EQ(
    ekf.initialize(stamp, p, Quatd(0, 0, 0, 0), P),
    EkfInitStatus::InvalidQuaternion);
  EXPECT_TRUE(ekf.state().initialized);

  cv::Matx<double, 7, 7> P_asym = P;
  P_asym(0, 1) = 1.0;
  P_asym(1, 0) = -1.0;
  EXPECT_EQ(
    ekf.initialize(stamp, p, q, P_asym), EkfInitStatus::InvalidCovariance);

  cv::Matx<double, 7, 7> P_neg = cv::Matx<double, 7, 7>::eye() * -1.0;
  EXPECT_EQ(
    ekf.initialize(stamp, p, q, P_neg), EkfInitStatus::InvalidCovariance);

  EXPECT_EQ(
    ekf.initialize(kTimestampMin - 1, p, q, P),
    EkfInitStatus::InvalidTimestamp);

  // Successful re-init replaces state.
  const Vec3d p2(3, 4, 5);
  ASSERT_EQ(ekf.initialize(stamp + 10, p2, q, P), EkfInitStatus::Ok);
  EXPECT_NEAR(cv::norm(ekf.state().p - p2), 0.0, 1e-12);
  EXPECT_EQ(ekf.state().stamp, stamp + 10);
}

// ---------------------------------------------------------------------------
// C. Quaternion normalization
// ---------------------------------------------------------------------------
TEST(VmtDirectPoseEkf, C_QuaternionNormalization)
{
  const Quatd q_raw(2.0, -1.0, 0.5, 0.25);
  Quatd q_hat;
  cv::Matx44d Jq;
  ASSERT_TRUE(DirectPoseEkf::quat_normalize_jacobian(q_raw, q_hat, Jq));
  EXPECT_TRUE(quat_is_unit(q_hat));
  EXPECT_NEAR(q_hat[0] / q_raw[0], q_hat[1] / q_raw[1], 1e-12);

  // Sign equivalence: physical orientation preserved; no forced qw >= 0 beyond
  // the input branch.
  Quatd q_neg = Quatd(-q_raw[0], -q_raw[1], -q_raw[2], -q_raw[3]);
  Quatd q_hat_neg;
  ASSERT_TRUE(DirectPoseEkf::quat_normalize_jacobian(q_neg, q_hat_neg, Jq));
  EXPECT_LT(quat_angle_deg(q_hat, q_hat_neg), 1e-10);
  EXPECT_LT(q_hat[0] * q_hat_neg[0], 0.0);
}

// ---------------------------------------------------------------------------
// D. Normalization Jacobian
// ---------------------------------------------------------------------------
TEST(VmtDirectPoseEkf, D_NormalizationJacobian)
{
  const Quatd q0(1.2, -0.4, 0.3, 0.1);
  Quatd q_hat;
  cv::Matx44d Jq;
  ASSERT_TRUE(DirectPoseEkf::quat_normalize_jacobian(q0, q_hat, Jq));

  const double h = 1e-7;
  cv::Matx44d J_fd = cv::Matx44d::zeros();
  for (int j = 0; j < 4; ++j) {
    Quatd qp = q0;
    Quatd qm = q0;
    qp[j] += h;
    qm[j] -= h;
    Quatd qp_n;
    Quatd qm_n;
    ASSERT_TRUE(quat_normalize(qp, qp_n));
    ASSERT_TRUE(quat_normalize(qm, qm_n));
    qp_n = quat_align_sign(qp_n, q_hat);
    qm_n = quat_align_sign(qm_n, q_hat);
    for (int i = 0; i < 4; ++i) {
      J_fd(i, j) = (qp_n[i] - qm_n[i]) / (2.0 * h);
    }
  }
  double max_err = 0;
  for (int i = 0; i < 4; ++i) {
    for (int j = 0; j < 4; ++j) {
      max_err = std::max(max_err, std::abs(Jq(i, j) - J_fd(i, j)));
    }
  }
  EXPECT_LT(max_err, 1e-6);

  std::ofstream ev(evidence_path("jacobian_normalize_fd.csv"));
  ev << "i,j,J,J_fd,abs_err\n";
  for (int i = 0; i < 4; ++i) {
    for (int j = 0; j < 4; ++j) {
      ev << i << "," << j << "," << Jq(i, j) << "," << J_fd(i, j) << ","
         << std::abs(Jq(i, j) - J_fd(i, j)) << "\n";
    }
  }

  // Full-state cov transform with cross-terms.
  const Vec3d p(0.5, -0.1, 1.0);
  cv::Matx<double, 7, 7> P = cv::Matx<double, 7, 7>::zeros();
  for (int i = 0; i < 7; ++i) {
    P(i, i) = 0.01 * (i + 1);
  }
  P(0, 4) = 0.001;
  P(4, 0) = 0.001;
  P(2, 6) = -0.0007;
  P(6, 2) = -0.0007;
  Vec3d p_n;
  Quatd q_n;
  cv::Matx<double, 7, 7> P_n;
  ASSERT_TRUE(
    DirectPoseEkf::normalize_state_covariance(p, q0, P, p_n, q_n, P_n));
  EXPECT_NEAR(cv::norm(p_n - p), 0.0, 0.0);
  EXPECT_TRUE(mat77_psd(P_n, 1e-9));
  EXPECT_LT(radial_null_norm(P_n, q_n), 1e-8);
  // Cross-terms survive (may change magnitude via JN).
  EXPECT_GT(std::abs(P_n(0, 4)) + std::abs(P_n(2, 6)), 0.0);
}

// ---------------------------------------------------------------------------
// E. Static nominal prediction
// ---------------------------------------------------------------------------
TEST(VmtDirectPoseEkf, E_StaticNominalPrediction)
{
  ProcessNoiseConfig noise;
  noise.s_p = kProvisionalSp_m2_per_s;
  noise.s_theta = kProvisionalStheta_rad2_per_s;
  DirectPoseEkf ekf(noise);

  const Timestamp t0 = seconds_to_timestamp(10.0);
  const Vec3d p(2.0, 1.0, 0.5);
  const Quatd q = quat_from_axis_angle(Vec3d(0, 0, 1), 0.4);
  ASSERT_EQ(ekf.initialize(t0, p, q, make_rank_deficient_P(q)), EkfInitStatus::Ok);

  ASSERT_EQ(ekf.predict(seconds_to_timestamp(10.5)), EkfPredictStatus::Ok);
  EXPECT_NEAR(cv::norm(ekf.state().p - p), 0.0, 1e-12);
  EXPECT_LT(quat_angle_deg(ekf.state().q, q), 1e-8);
}

// ---------------------------------------------------------------------------
// F. Zero process noise
// ---------------------------------------------------------------------------
TEST(VmtDirectPoseEkf, F_ZeroProcessNoise)
{
  DirectPoseEkf ekf;  // default zero noise
  const Timestamp t0 = seconds_to_timestamp(0.0);
  const Quatd q = quat_from_axis_angle(Vec3d(1, 0, 0), 0.2);
  const cv::Matx<double, 7, 7> P0 = make_rank_deficient_P(q);
  ASSERT_EQ(
    ekf.initialize(t0, Vec3d(0, 0, 0), q, P0), EkfInitStatus::Ok);
  const cv::Matx<double, 7, 7> P_before = ekf.state().P;

  ASSERT_EQ(ekf.predict(seconds_to_timestamp(5.0)), EkfPredictStatus::Ok);
  double max_d = 0;
  for (int i = 0; i < 7; ++i) {
    for (int j = 0; j < 7; ++j) {
      max_d = std::max(max_d, std::abs(ekf.state().P(i, j) - P_before(i, j)));
    }
  }
  EXPECT_LT(max_d, 1e-12);
}

// ---------------------------------------------------------------------------
// G. Angular process noise Jacobian
// ---------------------------------------------------------------------------
TEST(VmtDirectPoseEkf, G_AngularProcessNoiseJacobian)
{
  const std::vector<Quatd> quats = {
    quat_identity(),
    quat_from_axis_angle(Vec3d(0, 1, 0), 0.7),
    quat_from_axis_angle(Vec3d(0.3, -0.5, 0.8), 1.1),
  };

  std::ofstream ev(evidence_path("jacobian_Gq_fd.csv"));
  ev << "case,max_abs_err\n";

  int case_i = 0;
  for (const Quatd & q0_in : quats) {
    Quatd q0;
    ASSERT_TRUE(quat_normalize(q0_in, q0));
    cv::Matx<double, 4, 3> Gq;
    ASSERT_TRUE(DirectPoseEkf::angular_process_jacobian(q0, Gq));

    // FD of q ⊗ Exp_q(w) at w=0. Exp_q(w) ≈ Rodrigues/quat of w.
    const double h = 1e-7;
    cv::Matx<double, 4, 3> G_fd = cv::Matx<double, 4, 3>::zeros();
    for (int j = 0; j < 3; ++j) {
      Vec3d wp(0, 0, 0);
      Vec3d wm(0, 0, 0);
      wp[j] = h;
      wm[j] = -h;
      Quatd ep;
      Quatd em;
      ASSERT_TRUE(rodrigues_to_quat(wp, ep));
      ASSERT_TRUE(rodrigues_to_quat(wm, em));
      Quatd qp = quat_multiply(q0, ep);
      Quatd qm = quat_multiply(q0, em);
      Quatd qp_n;
      Quatd qm_n;
      ASSERT_TRUE(quat_normalize(qp, qp_n));
      ASSERT_TRUE(quat_normalize(qm, qm_n));
      qp_n = quat_align_sign(qp_n, q0);
      qm_n = quat_align_sign(qm_n, q0);
      for (int i = 0; i < 4; ++i) {
        G_fd(i, j) = (qp_n[i] - qm_n[i]) / (2.0 * h);
      }
    }

    double max_err = 0;
    for (int i = 0; i < 4; ++i) {
      for (int j = 0; j < 3; ++j) {
        max_err = std::max(max_err, std::abs(Gq(i, j) - G_fd(i, j)));
      }
    }
    EXPECT_LT(max_err, 5e-6) << "case " << case_i;
    ev << case_i++ << "," << max_err << "\n";
  }
}

// ---------------------------------------------------------------------------
// H. Process covariance
// ---------------------------------------------------------------------------
TEST(VmtDirectPoseEkf, H_ProcessCovariance)
{
  ProcessNoiseConfig noise;
  noise.s_p = kProvisionalSp_m2_per_s;
  noise.s_theta = kProvisionalStheta_rad2_per_s;
  const Quatd q = quat_from_axis_angle(Vec3d(0.2, 0.5, -0.1), 0.9);
  const double dt = 0.25;

  cv::Matx<double, 7, 7> Q;
  ASSERT_TRUE(DirectPoseEkf::discrete_process_covariance(q, dt, noise, Q));

  // Independent reference.
  cv::Matx<double, 7, 6> G;
  ASSERT_TRUE(DirectPoseEkf::process_noise_jacobian(q, G));
  cv::Matx66d S = cv::Matx66d::zeros();
  for (int i = 0; i < 3; ++i) {
    S(i, i) = noise.s_p;
    S(3 + i, 3 + i) = noise.s_theta;
  }
  cv::Matx<double, 7, 7> Q_ref = dt * (G * S * G.t());
  Q_ref = 0.5 * (Q_ref + Q_ref.t());

  double max_err = 0;
  for (int i = 0; i < 7; ++i) {
    for (int j = 0; j < 7; ++j) {
      max_err = std::max(max_err, std::abs(Q(i, j) - Q_ref(i, j)));
      EXPECT_NEAR(Q(i, j), Q(j, i), 1e-14);
    }
  }
  EXPECT_LT(max_err, 1e-15);
  EXPECT_TRUE(mat77_psd(Q, 1e-12));
  EXPECT_LT(radial_null_norm(Q, q), 1e-12);

  write_mat77_csv(
    evidence_path("process_Q_example.csv"), Q, "Q(dt=0.25) example");
}

// ---------------------------------------------------------------------------
// I. Noise and time scaling
// ---------------------------------------------------------------------------
TEST(VmtDirectPoseEkf, I_NoiseAndTimeScaling)
{
  const Quatd q = quat_identity();
  ProcessNoiseConfig n1;
  n1.s_p = 1e-4;
  n1.s_theta = 1e-3;
  ProcessNoiseConfig n2 = n1;
  n2.s_p *= 4.0;
  n2.s_theta *= 4.0;

  cv::Matx<double, 7, 7> Q_dt;
  cv::Matx<double, 7, 7> Q_2dt;
  cv::Matx<double, 7, 7> Q_4noise;
  ASSERT_TRUE(DirectPoseEkf::discrete_process_covariance(q, 1.0, n1, Q_dt));
  ASSERT_TRUE(DirectPoseEkf::discrete_process_covariance(q, 2.0, n1, Q_2dt));
  ASSERT_TRUE(DirectPoseEkf::discrete_process_covariance(q, 1.0, n2, Q_4noise));

  // Q ∝ Δt and ∝ intensities.
  for (int i = 0; i < 7; ++i) {
    for (int j = 0; j < 7; ++j) {
      EXPECT_NEAR(Q_2dt(i, j), 2.0 * Q_dt(i, j), 1e-14);
      EXPECT_NEAR(Q_4noise(i, j), 4.0 * Q_dt(i, j), 1e-14);
    }
  }

  std::ofstream ev(evidence_path("covariance_growth_vs_time.csv"));
  ev << "dt,trace_P,frobenius_Q\n";
  ProcessNoiseConfig noise = n1;
  DirectPoseEkf ekf(noise);
  ASSERT_EQ(
    ekf.initialize(
      seconds_to_timestamp(0.0), Vec3d(0, 0, 0), q, make_rank_deficient_P(q)),
    EkfInitStatus::Ok);
  for (double dt : {0.1, 0.5, 1.0, 2.0, 5.0, 10.0}) {
    DirectPoseEkf step(noise);
    ASSERT_EQ(
      step.initialize(
        seconds_to_timestamp(0.0), Vec3d(0, 0, 0), q, make_rank_deficient_P(q)),
      EkfInitStatus::Ok);
    ASSERT_EQ(step.predict(seconds_to_timestamp(dt)), EkfPredictStatus::Ok);
    double tr = 0;
    for (int i = 0; i < 7; ++i) {
      tr += step.state().P(i, i);
    }
    cv::Matx<double, 7, 7> Q;
    DirectPoseEkf::discrete_process_covariance(q, dt, noise, Q);
    ev << dt << "," << tr << "," << frobenius(Q) << "\n";
  }
}

// ---------------------------------------------------------------------------
// J. Repeated predictions
// ---------------------------------------------------------------------------
TEST(VmtDirectPoseEkf, J_RepeatedPredictions)
{
  ProcessNoiseConfig noise;
  noise.s_p = kProvisionalSp_m2_per_s;
  noise.s_theta = kProvisionalStheta_rad2_per_s;
  const Quatd q = quat_from_axis_angle(Vec3d(0, 1, 0), 0.3);
  const cv::Matx<double, 7, 7> P0 = make_rank_deficient_P(q);

  DirectPoseEkf once(noise);
  ASSERT_EQ(
    once.initialize(seconds_to_timestamp(0.0), Vec3d(1, 0, 0), q, P0),
    EkfInitStatus::Ok);
  ASSERT_EQ(once.predict(seconds_to_timestamp(1.0)), EkfPredictStatus::Ok);

  DirectPoseEkf many(noise);
  ASSERT_EQ(
    many.initialize(seconds_to_timestamp(0.0), Vec3d(1, 0, 0), q, P0),
    EkfInitStatus::Ok);
  for (int k = 1; k <= 10; ++k) {
    ASSERT_EQ(
      many.predict(seconds_to_timestamp(0.1 * k)), EkfPredictStatus::Ok);
  }

  double max_d = 0;
  for (int i = 0; i < 7; ++i) {
    for (int j = 0; j < 7; ++j) {
      max_d =
        std::max(max_d, std::abs(once.state().P(i, j) - many.state().P(i, j)));
    }
  }
  // Static model: Q additive and state-fixed ⇒ repeated steps match one jump.
  EXPECT_LT(max_d, 1e-10);

  std::ofstream ev(evidence_path("repeated_prediction_consistency.csv"));
  ev << "i,j,P_once,P_many,abs_err\n";
  for (int i = 0; i < 7; ++i) {
    for (int j = 0; j < 7; ++j) {
      ev << i << "," << j << "," << once.state().P(i, j) << ","
         << many.state().P(i, j) << ","
         << std::abs(once.state().P(i, j) - many.state().P(i, j)) << "\n";
    }
  }
}

// ---------------------------------------------------------------------------
// K. Timestamp handling
// ---------------------------------------------------------------------------
TEST(VmtDirectPoseEkf, K_TimestampHandling)
{
  DirectPoseEkf ekf;
  EXPECT_EQ(
    ekf.predict(seconds_to_timestamp(1.0)), EkfPredictStatus::NotInitialized);

  const Quatd q = quat_identity();
  ASSERT_EQ(
    ekf.initialize(
      seconds_to_timestamp(5.0), Vec3d(0, 0, 0), q, make_rank_deficient_P(q)),
    EkfInitStatus::Ok);
  const DirectPoseState before = ekf.state();

  ASSERT_EQ(ekf.predict(seconds_to_timestamp(5.0)), EkfPredictStatus::Ok);
  EXPECT_EQ(ekf.state().stamp, before.stamp);

  EXPECT_EQ(
    ekf.predict(seconds_to_timestamp(4.0)), EkfPredictStatus::BackwardTime);
  EXPECT_EQ(ekf.state().stamp, before.stamp);
  EXPECT_NEAR(cv::norm(ekf.state().p - before.p), 0.0, 0.0);

  EXPECT_EQ(
    ekf.predict(kTimestampMin - 1), EkfPredictStatus::InvalidTimestamp);
}

// ---------------------------------------------------------------------------
// L. Long observation gap
// ---------------------------------------------------------------------------
TEST(VmtDirectPoseEkf, L_LongObservationGap)
{
  ProcessNoiseConfig noise;
  noise.s_p = kProvisionalSp_m2_per_s;
  noise.s_theta = kProvisionalStheta_rad2_per_s;
  DirectPoseEkf ekf(noise);
  const Vec3d p(0.5, 0.5, 1.0);
  const Quatd q = quat_from_axis_angle(Vec3d(0, 0, 1), 0.15);
  const cv::Matx<double, 7, 7> P0 = make_rank_deficient_P(q);
  ASSERT_EQ(
    ekf.initialize(seconds_to_timestamp(0.0), p, q, P0), EkfInitStatus::Ok);

  const double gap_s = 60.0;
  ASSERT_EQ(ekf.predict(seconds_to_timestamp(gap_s)), EkfPredictStatus::Ok);
  EXPECT_NEAR(cv::norm(ekf.state().p - p), 0.0, 1e-12);
  EXPECT_LT(quat_angle_deg(ekf.state().q, q), 1e-8);

  cv::Matx<double, 7, 7> Q;
  ASSERT_TRUE(DirectPoseEkf::discrete_process_covariance(q, gap_s, noise, Q));
  // P ≈ JN (P0 + Q) JNᵀ; with unit q already, growth ≈ Q on tangent.
  EXPECT_GT(frobenius(ekf.state().P) , frobenius(P0));
  EXPECT_LT(radial_null_norm(ekf.state().P, ekf.state().q), 1e-8);
  EXPECT_TRUE(mat77_psd(ekf.state().P, 1e-9));

  write_mat77_csv(
    evidence_path("covariance_predicted_60s.csv"),
    ekf.state().P,
    "P after 60 s gap with provisional process noise");

  std::ofstream ev(evidence_path("covariance_eigen_radial.csv"));
  ev << "eigenvalue_index,eigenvalue,radial_null_norm\n";
  cv::Mat evals;
  cv::eigen(cv::Mat(0.5 * (ekf.state().P + ekf.state().P.t())), evals);
  const double radial = radial_null_norm(ekf.state().P, ekf.state().q);
  for (int i = 0; i < 7; ++i) {
    ev << i << "," << evals.at<double>(i) << "," << radial << "\n";
  }
}

// ---------------------------------------------------------------------------
// M. Integration with map-frame measurements
// ---------------------------------------------------------------------------
TEST(VmtDirectPoseEkf, M_MapFrameMeasurementIntegration)
{
  CameraCalibration calib;
  calib.K = cv::Matx33d(500, 0, 320, 0, 500, 240, 0, 0, 1);
  calib.distortion_model = DistortionModel::None;
  calib.image_width = 640;
  calib.image_height = 480;
  const double side = 0.25;
  const Timestamp stamp = seconds_to_timestamp(20.0);

  CameraExtrinsics ext;
  ext.p_BC = Vec3d(0.1, 0.0, 0.05);
  {
    const cv::Matx33d R_opt(
      0, 0, 1,
      -1, 0, 0,
      0, -1, 0);
    cv::Mat rvec;
    cv::Rodrigues(cv::Mat(R_opt), rvec);
    ASSERT_TRUE(rodrigues_to_quat(
      Vec3d(rvec.at<double>(0), rvec.at<double>(1), rvec.at<double>(2)),
      ext.q_BC));
  }

  CameraPoseQuery query;
  query.set_extrinsics(ext);
  ASSERT_EQ(
    query.navigation().insert_position({stamp, Vec3d(0, 0, 1.0)}),
    NavInsertStatus::Ok);
  ASSERT_EQ(
    query.navigation().insert_attitude({stamp, quat_identity()}),
    NavInsertStatus::Ok);
  CameraPose cam;
  ASSERT_EQ(query.query(stamp, cam), NavQueryStatus::Ok);

  const Vec3d p_MA_gt(2.0, 0.1, 0.95);
  const Quatd q_MA_gt =
    quat_from_axis_angle(Vec3d(0, 1, 0), 90.0 * CV_PI / 180.0);
  cv::Matx33d R_MC;
  cv::Matx33d R_MA;
  ASSERT_TRUE(quat_to_rotation_matrix(cam.q_MC, R_MC));
  ASSERT_TRUE(quat_to_rotation_matrix(q_MA_gt, R_MA));
  const cv::Matx33d R_CA = R_MC.t() * R_MA;
  const Vec3d t_CA = R_MC.t() * (p_MA_gt - cam.p_MC);
  cv::Mat rvec_mat;
  cv::Rodrigues(cv::Mat(R_CA), rvec_mat);
  const Vec3d r_CA(
    rvec_mat.at<double>(0), rvec_mat.at<double>(1), rvec_mat.at<double>(2));

  const auto obj = square_marker_object_points_vec(side);
  std::vector<cv::Point2d> img;
  cv::projectPoints(
    obj, r_CA, t_CA, cv::Mat(calib.K), distortion_coeffs_mat(calib), img);
  MarkerObservation obs;
  obs.id = 42;
  for (int i = 0; i < 4; ++i) {
    obs.corners[static_cast<std::size_t>(i)] = cv::Point2f(
      static_cast<float>(img[static_cast<std::size_t>(i)].x),
      static_cast<float>(img[static_cast<std::size_t>(i)].y));
  }

  MarkerPoseResult pose;
  ASSERT_EQ(
    SquareMarkerPnp().localize(obs, calib, side, pose), LocalizeStatus::Ok);
  ASSERT_GE(count_valid_candidates(pose), 1);

  // Prefer candidate closest to GT map pose after transform.
  MapPoseTransformer xform;
  ImageNoiseModel noise_img;
  noise_img.sigma_u_px = 0.5;
  PnpCovarianceEstimator cov_est;
  MapMarkerMeasurement best_m;
  double best_score = 1e300;
  bool found = false;
  for (const auto & c : pose.candidates) {
    if (!c.geometrically_valid) {
      continue;
    }
    PnpCovarianceResult cov;
    cov_est.estimate(c, calib, side, noise_img, cov);
    MapMarkerMeasurement m;
    ASSERT_EQ(
      xform.transform(obs.id, stamp, c, cam, &cov, m),
      MapTransformStatus::Ok);
    if (!m.pose_valid || !m.covariance_valid) {
      continue;
    }
    const double s =
      cv::norm(m.p_MA - p_MA_gt) + 0.01 * quat_angle_deg(m.q_MA, q_MA_gt);
    if (s < best_score) {
      best_score = s;
      best_m = m;
      found = true;
    }
  }
  ASSERT_TRUE(found);
  ASSERT_TRUE(best_m.covariance_valid);

  ProcessNoiseConfig noise;
  noise.s_p = kProvisionalSp_m2_per_s;
  noise.s_theta = kProvisionalStheta_rad2_per_s;
  DirectPoseEkf ekf(noise);
  ASSERT_EQ(
    ekf.initialize(best_m.stamp, best_m.p_MA, best_m.q_MA, best_m.covariance),
    EkfInitStatus::Ok)
    << "rank-deficient map-frame R_M must be accepted";

  EXPECT_LT(radial_null_norm(ekf.state().P, ekf.state().q), 1e-6);
  ASSERT_EQ(
    ekf.predict(seconds_to_timestamp(20.5)), EkfPredictStatus::Ok);
  EXPECT_NEAR(cv::norm(ekf.state().p - best_m.p_MA), 0.0, 1e-12);

  write_mat77_csv(
    evidence_path("covariance_from_map_measurement.csv"),
    best_m.covariance,
    "R_M used to initialize DirectPoseEkf");
  write_mat77_csv(
    evidence_path("covariance_after_predict_from_map.csv"),
    ekf.state().P,
    "P after 0.5 s prediction from map-frame init");
}
