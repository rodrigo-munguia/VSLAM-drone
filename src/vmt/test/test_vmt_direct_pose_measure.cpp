// Direct-state EKF measurement correction (VMT-IMPL-A5b).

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
#include <random>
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

cv::Matx<double, 7, 7> make_rank_deficient_P(
  const Quatd & q_unit, double pos_var = 1e-2, double ang_var = 1e-3)
{
  cv::Matx<double, 7, 7> A = cv::Matx<double, 7, 7>::zeros();
  A(0, 0) = std::sqrt(pos_var);
  A(1, 1) = std::sqrt(pos_var * 1.1);
  A(2, 2) = std::sqrt(pos_var * 0.9);
  A(3, 3) = std::sqrt(ang_var);
  A(4, 4) = std::sqrt(ang_var * 1.2);
  A(5, 5) = std::sqrt(ang_var * 0.8);
  A(6, 6) = std::sqrt(ang_var);
  A(0, 4) = 0.1 * std::sqrt(pos_var * ang_var);
  A(1, 5) = -0.08 * std::sqrt(pos_var * ang_var);
  cv::Matx<double, 7, 7> P = A * A.t();
  for (int i = 0; i < 7; ++i) {
    P(i, i) += 1e-12;
  }
  Vec3d p0(0, 0, 0);
  Vec3d p_out;
  Quatd q_out;
  cv::Matx<double, 7, 7> P_n;
  EXPECT_TRUE(DirectPoseEkf::normalize_state_covariance(
    p0, q_unit, P, p_out, q_out, P_n));
  return P_n;
}

MapMarkerMeasurement make_measurement(
  Timestamp stamp,
  const Vec3d & p,
  const Quatd & q,
  const cv::Matx<double, 7, 7> & R)
{
  MapMarkerMeasurement m;
  m.marker_id = 1;
  m.stamp = stamp;
  m.p_MA = p;
  EXPECT_TRUE(quat_normalize(q, m.q_MA));
  m.pose_valid = true;
  m.covariance_valid = true;
  m.covariance = R;
  m.status = MapTransformStatus::Ok;
  m.message = "synthetic";
  return m;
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
  cv::Mat evals;
  cv::eigen(cv::Mat(0.5 * (S + S.t())), evals);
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

void flip_measurement_sign(MapMarkerMeasurement & m)
{
  m.q_MA = Quatd(-m.q_MA[0], -m.q_MA[1], -m.q_MA[2], -m.q_MA[3]);
  for (int i = 0; i < 3; ++i) {
    for (int j = 3; j < 7; ++j) {
      m.covariance(i, j) = -m.covariance(i, j);
      m.covariance(j, i) = -m.covariance(j, i);
    }
  }
}

}  // namespace

// ---------------------------------------------------------------------------
// A. Measurement preconditions
// ---------------------------------------------------------------------------
TEST(VmtDirectPoseMeasure, A_MeasurementPreconditions)
{
  DirectPoseEkf ekf;
  MapMarkerMeasurement m = make_measurement(
    seconds_to_timestamp(1.0), Vec3d(0, 0, 0), quat_identity(),
    make_rank_deficient_P(quat_identity()));
  MeasurementEvaluation ev;
  EXPECT_EQ(ekf.evaluate(m, ev), EkfMeasureStatus::NotInitialized);

  const Quatd q = quat_identity();
  ASSERT_EQ(
    ekf.initialize(
      seconds_to_timestamp(1.0), Vec3d(0, 0, 0), q, make_rank_deficient_P(q)),
    EkfInitStatus::Ok);
  const DirectPoseState saved = ekf.state();

  MapMarkerMeasurement bad = m;
  bad.pose_valid = false;
  EXPECT_EQ(ekf.correct(bad), EkfMeasureStatus::InvalidMeasurement);
  EXPECT_NEAR(cv::norm(ekf.state().p - saved.p), 0.0, 0.0);

  bad = m;
  bad.covariance_valid = false;
  EXPECT_EQ(ekf.correct(bad), EkfMeasureStatus::InvalidCovariance);

  bad = m;
  bad.stamp = seconds_to_timestamp(2.0);
  EXPECT_EQ(ekf.correct(bad), EkfMeasureStatus::TimestampMismatch);
  EXPECT_EQ(ekf.state().stamp, saved.stamp);
}

// ---------------------------------------------------------------------------
// B. Quaternion sign alignment
// ---------------------------------------------------------------------------
TEST(VmtDirectPoseMeasure, B_QuaternionSignAlignment)
{
  const Timestamp stamp = seconds_to_timestamp(2.0);
  const Quatd q = quat_from_axis_angle(Vec3d(0.2, 0.5, 0.1), 0.4);
  const Vec3d p(1.0, 0.2, 0.5);
  const cv::Matx<double, 7, 7> P = make_rank_deficient_P(q, 0.05, 0.01);
  const cv::Matx<double, 7, 7> R = make_rank_deficient_P(q, 0.01, 0.002);

  DirectPoseEkf ekf_a;
  DirectPoseEkf ekf_b;
  ASSERT_EQ(ekf_a.initialize(stamp, p, q, P), EkfInitStatus::Ok);
  ASSERT_EQ(ekf_b.initialize(stamp, p, q, P), EkfInitStatus::Ok);

  MapMarkerMeasurement m_pos = make_measurement(
    stamp, Vec3d(1.05, 0.18, 0.52),
    quat_from_axis_angle(Vec3d(0.2, 0.5, 0.1), 0.45), R);
  MapMarkerMeasurement m_neg = m_pos;
  flip_measurement_sign(m_neg);

  MeasurementEvaluation ev_a;
  MeasurementEvaluation ev_b;
  ASSERT_EQ(ekf_a.correct(m_pos, &ev_a), EkfMeasureStatus::Ok);
  ASSERT_EQ(ekf_b.correct(m_neg, &ev_b), EkfMeasureStatus::Ok);
  EXPECT_TRUE(ev_b.sign_flipped);
  EXPECT_NEAR(ev_a.nis, ev_b.nis, 1e-9);
  EXPECT_NEAR(cv::norm(ekf_a.state().p - ekf_b.state().p), 0.0, 1e-10);
  EXPECT_LT(quat_angle_deg(ekf_a.state().q, ekf_b.state().q), 1e-6);

  std::ofstream ev(evidence_path("quaternion_sign_invariance.csv"));
  ev << "nis_pos,nis_neg,pos_err,rot_err_deg,sign_flipped_neg\n";
  ev << ev_a.nis << "," << ev_b.nis << ","
     << cv::norm(ekf_a.state().p - ekf_b.state().p) << ","
     << quat_angle_deg(ekf_a.state().q, ekf_b.state().q) << ","
     << ev_b.sign_flipped << "\n";
}

// ---------------------------------------------------------------------------
// C. Measurement projection
// ---------------------------------------------------------------------------
TEST(VmtDirectPoseMeasure, C_MeasurementProjection)
{
  const Quatd q = quat_from_axis_angle(Vec3d(0.3, -0.2, 0.7), 0.8);
  cv::Matx<double, 4, 3> E;
  ASSERT_TRUE(DirectPoseEkf::angular_tangent_basis(q, E));
  const cv::Matx33d EtE = E.t() * E;
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      EXPECT_NEAR(EtE(i, j), (i == j) ? 1.0 : 0.0, 1e-12);
    }
  }
  cv::Vec4d qv(q[0], q[1], q[2], q[3]);
  const cv::Vec3d Etq = E.t() * qv;
  EXPECT_NEAR(cv::norm(Etq), 0.0, 1e-12);

  cv::Matx<double, 6, 7> L;
  ASSERT_TRUE(DirectPoseEkf::measurement_projection(q, L));
  EXPECT_NEAR(L(0, 0), 1.0, 0.0);
  EXPECT_NEAR(L(2, 2), 1.0, 0.0);

  // Projected residual ≈ 2 sin(θ/2) for pure orientation discrepancy.
  std::ofstream ev(evidence_path("projection_2sin_half_theta.csv"));
  ev << "theta_deg,projected_residual,two_sin_half,abs_err\n";
  for (double th_deg : {1.0, 5.0, 15.0, 30.0, 60.0}) {
    const double th = th_deg * CV_PI / 180.0;
    const Quatd q_m = quat_multiply(q, quat_from_axis_angle(Vec3d(0, 0, 1), th));
    cv::Vec<double, 7> dz;
    for (int i = 0; i < 3; ++i) {
      dz(i) = 0.0;
    }
    for (int i = 0; i < 4; ++i) {
      dz(3 + i) = q_m[i] - q[i];
    }
    const cv::Vec<double, 6> nu = L * dz;
    const double proj = std::sqrt(nu(3) * nu(3) + nu(4) * nu(4) + nu(5) * nu(5));
    const double expect = 2.0 * std::sin(0.5 * th);
    EXPECT_NEAR(proj, expect, 1e-6) << "th_deg=" << th_deg;
    ev << th_deg << "," << proj << "," << expect << ","
       << std::abs(proj - expect) << "\n";
  }
}

// ---------------------------------------------------------------------------
// D. Projected covariance
// ---------------------------------------------------------------------------
TEST(VmtDirectPoseMeasure, D_ProjectedCovariance)
{
  const Quatd q = quat_from_axis_angle(Vec3d(1, 0, 0), 0.3);
  const cv::Matx<double, 7, 7> R = make_rank_deficient_P(q, 0.02, 0.005);
  ASSERT_GT(std::abs(R(0, 4)), 0.0);

  cv::Matx<double, 6, 7> L;
  ASSERT_TRUE(DirectPoseEkf::measurement_projection(q, L));
  const cv::Matx66d R6 = 0.5 * ((L * R * L.t()) + (L * R * L.t()).t());

  // Independent reference with same L.
  cv::Matx66d R6_ref = cv::Matx66d::zeros();
  for (int i = 0; i < 6; ++i) {
    for (int j = 0; j < 6; ++j) {
      double s = 0;
      for (int a = 0; a < 7; ++a) {
        for (int b = 0; b < 7; ++b) {
          s += L(i, a) * R(a, b) * L(j, b);
        }
      }
      R6_ref(i, j) = s;
    }
  }
  double max_err = 0;
  for (int i = 0; i < 6; ++i) {
    for (int j = 0; j < 6; ++j) {
      max_err = std::max(max_err, std::abs(R6(i, j) - R6_ref(i, j)));
    }
  }
  EXPECT_LT(max_err, 1e-14);
  EXPECT_GT(std::abs(R6(0, 3)) + std::abs(R6(1, 4)), 0.0);
}

// ---------------------------------------------------------------------------
// E. Innovation evaluation (non-mutating)
// ---------------------------------------------------------------------------
TEST(VmtDirectPoseMeasure, E_InnovationEvaluation)
{
  const Timestamp stamp = seconds_to_timestamp(3.0);
  const Quatd q = quat_identity();
  const Vec3d p(0, 0, 1);
  const cv::Matx<double, 7, 7> P = make_rank_deficient_P(q, 0.04, 0.01);
  DirectPoseEkf ekf;
  ASSERT_EQ(ekf.initialize(stamp, p, q, P), EkfInitStatus::Ok);
  const DirectPoseState before = ekf.state();

  MapMarkerMeasurement m = make_measurement(
    stamp, Vec3d(0.1, -0.05, 1.02),
    quat_from_axis_angle(Vec3d(0, 0, 1), 0.05),
    make_rank_deficient_P(q, 0.01, 0.002));

  MeasurementEvaluation ev;
  ASSERT_EQ(ekf.evaluate(m, ev), EkfMeasureStatus::Ok);
  EXPECT_NEAR(cv::norm(ekf.state().p - before.p), 0.0, 0.0);
  EXPECT_EQ(ekf.state().stamp, before.stamp);

  // Independent NIS: νᵀ S⁻¹ ν via Cholesky solve.
  cv::Mat Smat = cv::Mat(ev.S);
  cv::Mat innov(6, 1, CV_64F);
  for (int i = 0; i < 6; ++i) {
    innov.at<double>(i) = ev.innovation(i);
  }
  cv::Mat w;
  ASSERT_TRUE(cv::solve(Smat, innov, w, cv::DECOMP_CHOLESKY));
  double nis_ref = 0;
  for (int i = 0; i < 6; ++i) {
    nis_ref += ev.innovation(i) * w.at<double>(i);
  }
  EXPECT_NEAR(ev.nis, nis_ref, 1e-10);

  std::ofstream f(evidence_path("innovation_reference.csv"));
  f << "nis,nis_ref,pos_err,orient_deg,proj_orient,S_cond,S_rank\n";
  f << ev.nis << "," << nis_ref << "," << ev.position_error_m << ","
    << ev.orientation_error_deg << "," << ev.projected_orientation_residual
    << "," << ev.S_condition_number << "," << ev.S_numerical_rank << "\n";
}

// ---------------------------------------------------------------------------
// F. Additive correction vs independent Kalman
// ---------------------------------------------------------------------------
TEST(VmtDirectPoseMeasure, F_AdditiveCorrectionReference)
{
  const Timestamp stamp = seconds_to_timestamp(4.0);
  const Quatd q = quat_from_axis_angle(Vec3d(0, 1, 0), 0.2);
  const Vec3d p(0.5, 0.0, 1.0);
  const cv::Matx<double, 7, 7> P = make_rank_deficient_P(q, 0.05, 0.02);
  DirectPoseEkf ekf;
  ASSERT_EQ(ekf.initialize(stamp, p, q, P), EkfInitStatus::Ok);
  const cv::Matx<double, 7, 7> P_pred = ekf.state().P;
  const Vec3d p_pred = ekf.state().p;
  const Quatd q_pred = ekf.state().q;

  MapMarkerMeasurement m = make_measurement(
    stamp, Vec3d(0.55, 0.02, 0.98),
    quat_multiply(q, quat_from_axis_angle(Vec3d(0, 0, 1), 0.03)),
    make_rank_deficient_P(q, 0.01, 0.005));

  MeasurementEvaluation ev;
  ASSERT_EQ(ekf.evaluate(m, ev), EkfMeasureStatus::Ok);

  // Independent Joseph + normalize reference from evaluation quantities.
  cv::Mat PHt = cv::Mat(P_pred * ev.H.t());
  cv::Mat Kt;
  ASSERT_TRUE(cv::solve(cv::Mat(ev.S), PHt.t(), Kt, cv::DECOMP_CHOLESKY));
  cv::Matx<double, 7, 6> K;
  for (int i = 0; i < 7; ++i) {
    for (int j = 0; j < 6; ++j) {
      K(i, j) = Kt.at<double>(j, i);
    }
  }
  cv::Vec<double, 7> x(
    p_pred[0], p_pred[1], p_pred[2],
    q_pred[0], q_pred[1], q_pred[2], q_pred[3]);
  const cv::Vec<double, 7> x_corr = x + K * ev.innovation;
  const cv::Matx<double, 7, 7> IKH =
    cv::Matx<double, 7, 7>::eye() - K * ev.H;
  cv::Matx<double, 7, 7> P_corr =
    IKH * P_pred * IKH.t() + K * ev.R6 * K.t();
  P_corr = 0.5 * (P_corr + P_corr.t());
  Vec3d p_ref;
  Quatd q_ref;
  cv::Matx<double, 7, 7> P_ref;
  ASSERT_TRUE(DirectPoseEkf::normalize_state_covariance(
    Vec3d(x_corr(0), x_corr(1), x_corr(2)),
    Quatd(x_corr(3), x_corr(4), x_corr(5), x_corr(6)),
    P_corr, p_ref, q_ref, P_ref));

  ASSERT_EQ(ekf.correct(m), EkfMeasureStatus::Ok);
  EXPECT_NEAR(cv::norm(ekf.state().p - p_ref), 0.0, 1e-10);
  EXPECT_LT(quat_angle_deg(ekf.state().q, q_ref), 1e-6);
  double max_p = 0;
  for (int i = 0; i < 7; ++i) {
    for (int j = 0; j < 7; ++j) {
      max_p = std::max(max_p, std::abs(ekf.state().P(i, j) - P_ref(i, j)));
    }
  }
  EXPECT_LT(max_p, 1e-10);
  EXPECT_EQ(ekf.state().stamp, stamp);

  write_mat77_csv(
    evidence_path("covariance_after_correction.csv"),
    ekf.state().P,
    "P after single Joseph correction");
}

// ---------------------------------------------------------------------------
// G. Position and orientation move toward measurement
// ---------------------------------------------------------------------------
TEST(VmtDirectPoseMeasure, G_CorrectionTowardMeasurement)
{
  const Timestamp stamp = seconds_to_timestamp(5.0);
  const Quatd q0 = quat_identity();
  const Vec3d p0(0, 0, 1);
  // Large prior uncertainty relative to measurement.
  DirectPoseEkf ekf;
  ASSERT_EQ(
    ekf.initialize(stamp, p0, q0, make_rank_deficient_P(q0, 1.0, 0.5)),
    EkfInitStatus::Ok);

  const Vec3d p_m(0.5, -0.2, 1.1);
  const Quatd q_m = quat_from_axis_angle(Vec3d(0, 0, 1), 20.0 * CV_PI / 180.0);
  MapMarkerMeasurement m = make_measurement(
    stamp, p_m, q_m, make_rank_deficient_P(q_m, 1e-4, 1e-4));

  const double pos_before = cv::norm(ekf.state().p - p_m);
  const double rot_before = quat_angle_deg(ekf.state().q, q_m);
  ASSERT_EQ(ekf.correct(m), EkfMeasureStatus::Ok);
  EXPECT_LT(cv::norm(ekf.state().p - p_m), pos_before);
  EXPECT_LT(quat_angle_deg(ekf.state().q, q_m), rot_before);
}

// ---------------------------------------------------------------------------
// H. Covariance Joseph / PSD / radial null
// ---------------------------------------------------------------------------
TEST(VmtDirectPoseMeasure, H_CovarianceBehavior)
{
  const Timestamp stamp = seconds_to_timestamp(6.0);
  const Quatd q = quat_from_axis_angle(Vec3d(0.1, 0.2, 0.3), 0.5);
  DirectPoseEkf ekf;
  ASSERT_EQ(
    ekf.initialize(stamp, Vec3d(1, 2, 3), q, make_rank_deficient_P(q, 0.1, 0.05)),
    EkfInitStatus::Ok);

  MapMarkerMeasurement m = make_measurement(
    stamp, Vec3d(1.02, 1.98, 3.01), q, make_rank_deficient_P(q, 0.01, 0.01));
  ASSERT_EQ(ekf.correct(m), EkfMeasureStatus::Ok);

  for (int i = 0; i < 7; ++i) {
    for (int j = 0; j < 7; ++j) {
      EXPECT_NEAR(ekf.state().P(i, j), ekf.state().P(j, i), 1e-12);
      EXPECT_TRUE(std::isfinite(ekf.state().P(i, j)));
    }
  }
  EXPECT_TRUE(mat77_psd(ekf.state().P, 1e-9));
  EXPECT_LT(radial_null_norm(ekf.state().P, ekf.state().q), 1e-8);
  EXPECT_TRUE(quat_is_unit(ekf.state().q));
}

// ---------------------------------------------------------------------------
// I. Singular / invalid innovation covariance
// ---------------------------------------------------------------------------
TEST(VmtDirectPoseMeasure, I_SingularInnovationCovariance)
{
  const Timestamp stamp = seconds_to_timestamp(7.0);
  const Quatd q = quat_identity();
  DirectPoseEkf ekf;
  ASSERT_EQ(
    ekf.initialize(
      stamp, Vec3d(0, 0, 0), q, make_rank_deficient_P(q, 1e-30, 1e-30)),
    EkfInitStatus::Ok);
  MapMarkerMeasurement m = make_measurement(
    stamp, Vec3d(0, 0, 0), q, cv::Matx<double, 7, 7>::zeros());
  MeasurementEvaluation ev;
  const EkfMeasureStatus st = ekf.evaluate(m, ev);
  const DirectPoseState before = ekf.state();
  EXPECT_EQ(ekf.correct(m, &ev), st);
  EXPECT_NEAR(cv::norm(ekf.state().p - before.p), 0.0, 0.0);

  // Exact zero P and R → singular S; must fail without mutation.
  DirectPoseEkf ekf2;
  cv::Matx<double, 7, 7> Pz = cv::Matx<double, 7, 7>::zeros();
  ASSERT_EQ(ekf2.initialize(stamp, Vec3d(0, 0, 0), q, Pz), EkfInitStatus::Ok);
  MapMarkerMeasurement mz = make_measurement(stamp, Vec3d(0, 0, 0), q, Pz);
  MeasurementEvaluation evz;
  const EkfMeasureStatus stz = ekf2.evaluate(mz, evz);
  EXPECT_EQ(stz, EkfMeasureStatus::InnovationCovarianceFailure);
  EXPECT_EQ(ekf2.correct(mz), EkfMeasureStatus::InnovationCovarianceFailure);
  EXPECT_EQ(ekf2.state().stamp, stamp);
  EXPECT_NEAR(cv::norm(ekf2.state().p), 0.0, 0.0);

  std::ofstream f(evidence_path("conditioning_findings.csv"));
  f << "case,status,S_cond,S_rank,message\n";
  f << "near_zero," << static_cast<int>(st) << "," << ev.S_condition_number
    << "," << ev.S_numerical_rank << "," << ev.message << "\n";
  f << "exact_zero," << static_cast<int>(stz) << "," << evz.S_condition_number
    << "," << evz.S_numerical_rank << "," << evz.message << "\n";
}

// ---------------------------------------------------------------------------
// J. Outlier evaluation + optional gate
// ---------------------------------------------------------------------------
TEST(VmtDirectPoseMeasure, J_OutlierEvaluation)
{
  const Timestamp stamp = seconds_to_timestamp(8.0);
  const Quatd q = quat_identity();
  DirectPoseEkf ekf;
  ASSERT_EQ(
    ekf.initialize(stamp, Vec3d(0, 0, 1), q, make_rank_deficient_P(q, 0.01, 0.01)),
    EkfInitStatus::Ok);

  MapMarkerMeasurement outlier = make_measurement(
    stamp, Vec3d(5.0, 0, 1),
    quat_from_axis_angle(Vec3d(0, 0, 1), 90.0 * CV_PI / 180.0),
    make_rank_deficient_P(q, 0.01, 0.01));

  MeasurementEvaluation ev;
  ASSERT_EQ(ekf.evaluate(outlier, ev), EkfMeasureStatus::Ok);
  EXPECT_GT(ev.nis, kChi2_6_p999);
  EXPECT_GT(ev.position_error_m, 4.0);
  EXPECT_GT(ev.orientation_error_deg, 80.0);

  MeasurementGateConfig gate;
  gate.enable_nis_gate = true;
  gate.nis_threshold = kChi2_6_p95;
  ekf.set_measurement_gate(gate);
  const DirectPoseState before = ekf.state();
  EXPECT_EQ(ekf.correct(outlier), EkfMeasureStatus::RejectedByGate);
  EXPECT_NEAR(cv::norm(ekf.state().p - before.p), 0.0, 0.0);
}

// ---------------------------------------------------------------------------
// K. Repeated measurements convergence
// ---------------------------------------------------------------------------
TEST(VmtDirectPoseMeasure, K_RepeatedMeasurements)
{
  const Quatd q_gt = quat_from_axis_angle(Vec3d(0, 0, 1), 0.15);
  const Vec3d p_gt(1.0, -0.5, 0.8);

  auto run_seq = [&](bool with_process_noise, const std::string & tag) {
    ProcessNoiseConfig noise;
    if (with_process_noise) {
      noise.s_p = kProvisionalSp_m2_per_s;
      noise.s_theta = kProvisionalStheta_rad2_per_s;
    }
    DirectPoseEkf ekf(noise);
    Timestamp t0 = seconds_to_timestamp(0.0);
    ASSERT_EQ(
      ekf.initialize(
        t0, Vec3d(0, 0, 1), quat_identity(),
        make_rank_deficient_P(quat_identity(), 1.0, 0.5)),
      EkfInitStatus::Ok);

    std::mt19937 rng(7);
    std::normal_distribution<double> Np(0.0, 0.02);
    std::normal_distribution<double> Nth(0.0, 0.5 * CV_PI / 180.0);

    std::ofstream csv(evidence_path("static_convergence_" + tag + ".csv"));
    csv << "k,t,pos_err,rot_err_deg,nis,quat_norm,radial_null,accepted\n";

    int accepted = 0;
    for (int k = 1; k <= 40; ++k) {
      const Timestamp tk = seconds_to_timestamp(0.1 * k);
      ASSERT_EQ(ekf.predict(tk), EkfPredictStatus::Ok);
      const Vec3d p_m(p_gt[0] + Np(rng), p_gt[1] + Np(rng), p_gt[2] + Np(rng));
      const Quatd q_m = quat_multiply(
        q_gt, quat_from_axis_angle(Vec3d(0, 0, 1), Nth(rng)));
      MapMarkerMeasurement m = make_measurement(
        tk, p_m, q_m, make_rank_deficient_P(q_m, 4e-4, 1e-4));
      MeasurementEvaluation ev;
      const EkfMeasureStatus st = ekf.correct(m, &ev);
      const int ok = (st == EkfMeasureStatus::Ok) ? 1 : 0;
      accepted += ok;
      const double qn = std::sqrt(
        ekf.state().q[0] * ekf.state().q[0] + ekf.state().q[1] * ekf.state().q[1] +
        ekf.state().q[2] * ekf.state().q[2] + ekf.state().q[3] * ekf.state().q[3]);
      csv << k << "," << 0.1 * k << ","
          << cv::norm(ekf.state().p - p_gt) << ","
          << quat_angle_deg(ekf.state().q, q_gt) << ","
          << ev.nis << "," << qn << ","
          << radial_null_norm(ekf.state().P, ekf.state().q) << "," << ok << "\n";
    }
    EXPECT_GT(accepted, 30);
    EXPECT_LT(cv::norm(ekf.state().p - p_gt), 0.05);
    EXPECT_LT(quat_angle_deg(ekf.state().q, q_gt), 3.0);
  };

  run_seq(false, "zero_q");
  run_seq(true, "rw_q");
}

// ---------------------------------------------------------------------------
// L. Quaternion representation invariance of state
// ---------------------------------------------------------------------------
TEST(VmtDirectPoseMeasure, L_StateQuaternionSignInvariance)
{
  const Timestamp stamp = seconds_to_timestamp(9.0);
  const Quatd q = quat_from_axis_angle(Vec3d(0.4, 0.1, -0.2), 0.6);
  const Vec3d p(0.3, 0.4, 0.5);
  cv::Matx<double, 7, 7> P = make_rank_deficient_P(q, 0.05, 0.02);

  DirectPoseEkf ekf_a;
  DirectPoseEkf ekf_b;
  ASSERT_EQ(ekf_a.initialize(stamp, p, q, P), EkfInitStatus::Ok);
  ASSERT_EQ(ekf_b.initialize(stamp, p, q, P), EkfInitStatus::Ok);
  DirectPoseState sb = ekf_b.state();
  ASSERT_TRUE(DirectPoseEkf::flip_state_quaternion_sign(sb));
  // Re-inject flipped state via initialize.
  ASSERT_EQ(ekf_b.initialize(stamp, sb.p, sb.q, sb.P), EkfInitStatus::Ok);

  MapMarkerMeasurement m = make_measurement(
    stamp, Vec3d(0.32, 0.41, 0.49),
    quat_multiply(q, quat_from_axis_angle(Vec3d(1, 0, 0), 0.02)),
    make_rank_deficient_P(q, 0.01, 0.005));
  ASSERT_EQ(ekf_a.correct(m), EkfMeasureStatus::Ok);
  ASSERT_EQ(ekf_b.correct(m), EkfMeasureStatus::Ok);
  EXPECT_NEAR(cv::norm(ekf_a.state().p - ekf_b.state().p), 0.0, 1e-9);
  EXPECT_LT(quat_angle_deg(ekf_a.state().q, ekf_b.state().q), 1e-5);
}

// ---------------------------------------------------------------------------
// M. Large orientation discrepancy characterization
// ---------------------------------------------------------------------------
TEST(VmtDirectPoseMeasure, M_LargeOrientationDiscrepancy)
{
  const Timestamp stamp = seconds_to_timestamp(10.0);
  const Quatd q0 = quat_identity();
  DirectPoseEkf ekf;
  ASSERT_EQ(
    ekf.initialize(
      stamp, Vec3d(0, 0, 1), q0, make_rank_deficient_P(q0, 0.05, 0.05)),
    EkfInitStatus::Ok);

  std::ofstream f(evidence_path("large_orientation_characterization.csv"));
  f << "theta_deg,status,nis,orient_err_deg,proj_residual,two_sin_half,"
       "corrected_rot_err_deg,finite\n";

  for (double th_deg : {5.0, 30.0, 60.0, 90.0, 120.0, 150.0}) {
    DirectPoseEkf local;
    ASSERT_EQ(
      local.initialize(
        stamp, Vec3d(0, 0, 1), q0, make_rank_deficient_P(q0, 0.05, 0.05)),
      EkfInitStatus::Ok);
    const double th = th_deg * CV_PI / 180.0;
    const Quatd q_m = quat_from_axis_angle(Vec3d(0, 0, 1), th);
    MapMarkerMeasurement m = make_measurement(
      stamp, Vec3d(0, 0, 1), q_m, make_rank_deficient_P(q_m, 0.01, 0.01));
    MeasurementEvaluation ev;
    const EkfMeasureStatus st = local.correct(m, &ev);
    const bool finite = quat_is_unit(local.state().q) &&
      std::isfinite(local.state().p[0]);
    EXPECT_TRUE(finite);
    f << th_deg << "," << static_cast<int>(st) << "," << ev.nis << ","
      << ev.orientation_error_deg << "," << ev.projected_orientation_residual
      << "," << (2.0 * std::sin(0.5 * th)) << ","
      << quat_angle_deg(local.state().q, q_m) << "," << finite << "\n";
    // Small/moderate: expect successful correction toward measurement.
    if (th_deg <= 60.0) {
      EXPECT_EQ(st, EkfMeasureStatus::Ok);
      EXPECT_LT(quat_angle_deg(local.state().q, q_m), th_deg);
    }
  }
}

// ---------------------------------------------------------------------------
// N. Geometric pipeline integration
// ---------------------------------------------------------------------------
TEST(VmtDirectPoseMeasure, N_GeometricPipelineIntegration)
{
  CameraCalibration calib;
  calib.K = cv::Matx33d(500, 0, 320, 0, 500, 240, 0, 0, 1);
  calib.distortion_model = DistortionModel::None;
  calib.image_width = 640;
  calib.image_height = 480;
  const double side = 0.25;

  CameraExtrinsics ext;
  ext.p_BC = Vec3d(0.1, 0.0, 0.05);
  {
    const cv::Matx33d R_opt(0, 0, 1, -1, 0, 0, 0, -1, 0);
    cv::Mat rvec;
    cv::Rodrigues(cv::Mat(R_opt), rvec);
    ASSERT_TRUE(rodrigues_to_quat(
      Vec3d(rvec.at<double>(0), rvec.at<double>(1), rvec.at<double>(2)),
      ext.q_BC));
  }

  const Vec3d p_gt(2.0, 0.1, 0.95);
  const Quatd q_gt =
    quat_from_axis_angle(Vec3d(0, 1, 0), 90.0 * CV_PI / 180.0);

  ProcessNoiseConfig noise;
  noise.s_p = kProvisionalSp_m2_per_s;
  noise.s_theta = kProvisionalStheta_rad2_per_s;
  DirectPoseEkf ekf(noise);

  // Init from first viewpoint measurement (evaluation-only correct branch).
  auto make_view = [&](Timestamp stamp, const Vec3d & p_MB, const Quatd & q_MB,
                       MapMarkerMeasurement & out_m) {
    CameraPoseQuery query;
    query.set_extrinsics(ext);
    query.navigation().positions().clear();
    query.navigation().attitudes().clear();
    ASSERT_EQ(
      query.navigation().insert_position({stamp, p_MB}), NavInsertStatus::Ok);
    ASSERT_EQ(
      query.navigation().insert_attitude({stamp, q_MB}), NavInsertStatus::Ok);
    CameraPose cam;
    ASSERT_EQ(query.query(stamp, cam), NavQueryStatus::Ok);

    cv::Matx33d R_MC;
    cv::Matx33d R_MA;
    ASSERT_TRUE(quat_to_rotation_matrix(cam.q_MC, R_MC));
    ASSERT_TRUE(quat_to_rotation_matrix(q_gt, R_MA));
    const cv::Matx33d R_CA = R_MC.t() * R_MA;
    const Vec3d t_CA = R_MC.t() * (p_gt - cam.p_MC);
    cv::Mat rvec_mat;
    cv::Rodrigues(cv::Mat(R_CA), rvec_mat);
    const Vec3d r_CA(
      rvec_mat.at<double>(0), rvec_mat.at<double>(1), rvec_mat.at<double>(2));

    const auto obj = square_marker_object_points_vec(side);
    std::vector<cv::Point2d> img;
    cv::projectPoints(
      obj, r_CA, t_CA, cv::Mat(calib.K), distortion_coeffs_mat(calib), img);
    MarkerObservation obs;
    obs.id = 99;
    for (int i = 0; i < 4; ++i) {
      obs.corners[static_cast<std::size_t>(i)] = cv::Point2f(
        static_cast<float>(img[static_cast<std::size_t>(i)].x),
        static_cast<float>(img[static_cast<std::size_t>(i)].y));
    }
    MarkerPoseResult pose;
    ASSERT_EQ(
      SquareMarkerPnp().localize(obs, calib, side, pose), LocalizeStatus::Ok);

    ImageNoiseModel img_noise;
    img_noise.sigma_u_px = 0.5;
    PnpCovarianceEstimator cov_est;
    MapPoseTransformer xform;
    double best = 1e300;
    bool found = false;
    for (const auto & c : pose.candidates) {
      if (!c.geometrically_valid) {
        continue;
      }
      PnpCovarianceResult cov;
      cov_est.estimate(c, calib, side, img_noise, cov);
      MapMarkerMeasurement m;
      ASSERT_EQ(
        xform.transform(obs.id, stamp, c, cam, &cov, m),
        MapTransformStatus::Ok);
      if (!m.pose_valid || !m.covariance_valid) {
        continue;
      }
      const double s =
        cv::norm(m.p_MA - p_gt) + 0.01 * quat_angle_deg(m.q_MA, q_gt);
      if (s < best) {
        best = s;
        out_m = m;
        found = true;
      }
    }
    ASSERT_TRUE(found);
  };

  std::ofstream csv(evidence_path("geometric_pipeline_integration.csv"));
  csv << "view,t,pos_err,rot_err_deg,nis,accepted\n";

  MapMarkerMeasurement m0;
  make_view(seconds_to_timestamp(0.0), Vec3d(0, 0, 1), quat_identity(), m0);
  ASSERT_EQ(
    ekf.initialize(m0.stamp, m0.p_MA, m0.q_MA, m0.covariance),
    EkfInitStatus::Ok);

  struct View
  {
    double t;
    Vec3d p_MB;
    Quatd q_MB;
  };
  const std::vector<View> views = {
    {0.2, Vec3d(0.2, 0.05, 1.0),
      quat_from_axis_angle(Vec3d(0, 0, 1), 5.0 * CV_PI / 180.0)},
    {0.4, Vec3d(0.35, -0.05, 1.02),
      quat_from_axis_angle(Vec3d(0, 0, 1), -8.0 * CV_PI / 180.0)},
    {0.6, Vec3d(0.1, 0.15, 0.98),
      quat_from_axis_angle(Vec3d(0, 0, 1), 12.0 * CV_PI / 180.0)},
    // Gap then reacquire
    {2.0, Vec3d(0.25, 0.0, 1.0),
      quat_from_axis_angle(Vec3d(0, 0, 1), 3.0 * CV_PI / 180.0)},
  };

  int accepted = 0;
  int view_i = 0;
  for (const View & v : views) {
    const Timestamp tk = seconds_to_timestamp(v.t);
    ASSERT_EQ(ekf.predict(tk), EkfPredictStatus::Ok);
    MapMarkerMeasurement m;
    make_view(tk, v.p_MB, v.q_MB, m);
    MeasurementEvaluation ev;
    const EkfMeasureStatus st = ekf.correct(m, &ev);
    if (st == EkfMeasureStatus::Ok) {
      ++accepted;
    }
    csv << view_i++ << "," << v.t << ","
        << cv::norm(ekf.state().p - p_gt) << ","
        << quat_angle_deg(ekf.state().q, q_gt) << ","
        << ev.nis << "," << (st == EkfMeasureStatus::Ok) << "\n";
  }
  EXPECT_GE(accepted, 3);
  EXPECT_LT(cv::norm(ekf.state().p - p_gt), 0.05);
  EXPECT_LT(quat_angle_deg(ekf.state().q, q_gt), 5.0);
}
