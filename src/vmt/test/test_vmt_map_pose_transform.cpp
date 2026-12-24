// Map-frame marker pose and covariance transformation (VMT-IMPL-A4b).

#include "aruco_observation.hpp"
#include "camera_calibration.hpp"
#include "camera_extrinsics.hpp"
#include "camera_pose_query.hpp"
#include "map_pose_transform.hpp"
#include "marker_geometry.hpp"
#include "nav_buffer.hpp"
#include "pnp_covariance.hpp"
#include "quat_math.hpp"
#include "rodrigues_quat.hpp"
#include "square_marker_pnp.hpp"

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>

#include <gtest/gtest.h>

#include <algorithm>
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

cv::Matx33d rvec_to_rot(const Vec3d & rvec)
{
  cv::Mat R;
  cv::Rodrigues(cv::Mat(rvec), R);
  cv::Matx33d out;
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      out(r, c) = R.at<double>(r, c);
    }
  }
  return out;
}

double rotation_geodesic_deg(const cv::Matx33d & R_a, const cv::Matx33d & R_b)
{
  const cv::Matx33d R_err = R_a.t() * R_b;
  const double tr = R_err(0, 0) + R_err(1, 1) + R_err(2, 2);
  const double cos_th = std::max(-1.0, std::min(1.0, 0.5 * (tr - 1.0)));
  return std::abs(std::acos(cos_th)) * 180.0 / CV_PI;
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

CameraCalibration make_calib()
{
  CameraCalibration c;
  c.K = cv::Matx33d(500, 0, 320, 0, 500, 240, 0, 0, 1);
  c.distortion_model = DistortionModel::None;
  c.image_width = 640;
  c.image_height = 480;
  return c;
}

MarkerObservation project_observation(
  int id,
  double side,
  const Vec3d & rvec,
  const Vec3d & tvec,
  const CameraCalibration & calib)
{
  const auto obj = square_marker_object_points_vec(side);
  std::vector<cv::Point2d> img;
  cv::projectPoints(
    obj, rvec, tvec, cv::Mat(calib.K), distortion_coeffs_mat(calib), img);
  MarkerObservation obs;
  obs.id = id;
  for (int i = 0; i < 4; ++i) {
    obs.corners[static_cast<std::size_t>(i)] = cv::Point2f(
      static_cast<float>(img[static_cast<std::size_t>(i)].x),
      static_cast<float>(img[static_cast<std::size_t>(i)].y));
  }
  return obs;
}

PoseCandidate make_candidate(const Vec3d & r, const Vec3d & t)
{
  PoseCandidate c;
  c.rvec = r;
  c.tvec = t;
  c.geometrically_valid = true;
  c.reprojection_rmse = 0.1;
  c.projected_size_px = 40.0;
  return c;
}

CameraPose make_camera(Timestamp stamp, const Vec3d & p, const Quatd & q)
{
  CameraPose cam;
  cam.stamp = stamp;
  cam.p_MC = p;
  EXPECT_TRUE(quat_normalize(q, cam.q_MC));
  return cam;
}

cv::Matx66d make_spd_sigma_with_cross()
{
  // Construct Σ = A Aᵀ + ε I so SPD with nontrivial cross-terms.
  cv::Matx66d A = cv::Matx66d::zeros();
  A(0, 0) = 0.02;
  A(1, 1) = 0.015;
  A(2, 2) = 0.018;
  A(3, 3) = 0.005;
  A(4, 4) = 0.006;
  A(5, 5) = 0.004;
  A(0, 3) = 0.001;
  A(1, 4) = -0.0008;
  A(2, 5) = 0.0005;
  A(3, 1) = 0.0003;
  A(4, 2) = -0.0002;
  A(5, 0) = 0.0004;
  cv::Matx66d S = A * A.t();
  for (int i = 0; i < 6; ++i) {
    S(i, i) += 1e-8;
  }
  return S;
}

PnpCovarianceResult make_valid_cov(const cv::Matx66d & S)
{
  PnpCovarianceResult r;
  r.status = CovarianceStatus::Ok;
  r.covariance_valid = true;
  r.covariance = S;
  r.jacobian_valid = false;
  r.numerical_rank = 6;
  return r;
}

bool mat77_psd(const cv::Matx<double, 7, 7> & S, double eig_tol)
{
  cv::Matx<double, 7, 7> Sym = 0.5 * (S + S.t());
  cv::Mat evals;
  cv::eigen(cv::Mat(Sym), evals);
  for (int i = 0; i < 7; ++i) {
    if (evals.at<double>(i) < -eig_tol) {
      return false;
    }
  }
  return true;
}

double radial_null_norm(const cv::Matx<double, 7, 7> & R, const Quatd & q)
{
  cv::Vec<double, 7> v;
  v(0) = 0;
  v(1) = 0;
  v(2) = 0;
  v(3) = q[0];
  v(4) = q[1];
  v(5) = q[2];
  v(6) = q[3];
  const cv::Vec<double, 7> Rv = R * v;
  double n2 = 0;
  for (int i = 0; i < 7; ++i) {
    n2 += Rv(i) * Rv(i);
  }
  return std::sqrt(n2);
}

int numerical_rank77(const cv::Matx<double, 7, 7> & S, double rel_tol)
{
  cv::Matx<double, 7, 7> Sym = 0.5 * (S + S.t());
  cv::Mat evals;
  cv::eigen(cv::Mat(Sym), evals);
  double smax = 0;
  for (int i = 0; i < 7; ++i) {
    smax = std::max(smax, std::abs(evals.at<double>(i)));
  }
  int rank = 0;
  for (int i = 0; i < 7; ++i) {
    if (evals.at<double>(i) > rel_tol * smax) {
      ++rank;
    }
  }
  return rank;
}

// Full native ξ → z_M used for finite-difference Jacobian checks.
bool xi_to_z(
  const Vec3d & r,
  const Vec3d & t,
  const CameraPose & cam,
  cv::Vec<double, 7> & z_out,
  Quatd * q_ref_for_sign = nullptr)
{
  Quatd q_CA;
  if (!rodrigues_to_quat(r, q_CA)) {
    return false;
  }
  cv::Matx33d R_MC;
  if (!quat_to_rotation_matrix(cam.q_MC, R_MC)) {
    return false;
  }
  const Vec3d p = cam.p_MC + R_MC * t;
  Quatd q = quat_multiply(cam.q_MC, q_CA);
  Quatd qn;
  if (!quat_normalize(q, qn)) {
    return false;
  }
  if (q_ref_for_sign != nullptr) {
    qn = quat_align_sign(qn, *q_ref_for_sign);
  }
  z_out(0) = p[0];
  z_out(1) = p[1];
  z_out(2) = p[2];
  z_out(3) = qn[0];
  z_out(4) = qn[1];
  z_out(5) = qn[2];
  z_out(6) = qn[3];
  return true;
}

void write_mat77_csv(
  const std::string & path,
  const cv::Matx<double, 7, 7> & M,
  const std::string & header_note)
{
  std::ofstream f(path);
  f << "# " << header_note << "\n";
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

}  // namespace

// ---------------------------------------------------------------------------
// A. Rodrigues → quaternion
// ---------------------------------------------------------------------------
TEST(VmtMapPoseTransform, A_RodriguesToQuaternion)
{
  const std::vector<Vec3d> rvecs = {
    Vec3d(0, 0, 0),
    Vec3d(1e-9, 0, 0),
    Vec3d(1e-4, -2e-4, 5e-5),
    Vec3d(0.3, -0.1, 0.2),
    Vec3d(0, 0, CV_PI * 0.99),
    Vec3d(1.0, 0.5, -0.7),
  };

  std::ofstream ev(evidence_path("rodrigues_quat_check.csv"));
  ev << "rx,ry,rz,geodesic_deg\n";

  for (const Vec3d & r : rvecs) {
    Quatd q;
    ASSERT_TRUE(rodrigues_to_quat(r, q));
    EXPECT_TRUE(quat_is_unit(q));

    cv::Matx33d R_cv = rvec_to_rot(r);
    cv::Matx33d R_q;
    ASSERT_TRUE(quat_to_rotation_matrix(q, R_q));
    const double geo = rotation_geodesic_deg(R_cv, R_q);
    EXPECT_LT(geo, 1e-6) << "r=" << r;
    ev << r[0] << "," << r[1] << "," << r[2] << "," << geo << "\n";
  }

  // Continuous branch: do not force qw >= 0 for near-π about +Z.
  Quatd q_pi;
  ASSERT_TRUE(rodrigues_to_quat(Vec3d(0, 0, CV_PI * 0.99), q_pi));
  // θ/2 ≈ 0.495π ⇒ qw = cos(θ/2) > 0 for 0.99π; check −r keeps branch.
  Quatd q_neg;
  ASSERT_TRUE(rodrigues_to_quat(Vec3d(0, 0, -CV_PI * 0.99), q_neg));
  EXPECT_GT(q_pi[0], 0.0);
  EXPECT_GT(q_neg[0], 0.0);
  EXPECT_LT(q_pi[3] * q_neg[3], 0.0);  // opposite vector parts
}

// ---------------------------------------------------------------------------
// B. Analytical J_qr vs finite differences
// ---------------------------------------------------------------------------
TEST(VmtMapPoseTransform, B_AnalyticalConversionJacobian)
{
  const std::vector<Vec3d> rvecs = {
    Vec3d(0, 0, 0),
    Vec3d(1e-8, 0, 0),
    Vec3d(1e-4, -2e-4, 1e-4),
    Vec3d(0.4, -0.2, 0.15),
    Vec3d(0.05, 0.9, -0.3),
    Vec3d(0, 0, CV_PI * 0.95),
  };

  std::ofstream ev(evidence_path("jacobian_Jqr_fd.csv"));
  ev << "case,max_abs_err\n";

  int case_i = 0;
  for (const Vec3d & r0 : rvecs) {
    Quatd q0;
    cv::Matx<double, 4, 3> J;
    ASSERT_TRUE(rodrigues_to_quat_jacobian(r0, q0, J, true));

    const double h = (cv::norm(r0) < 1e-6) ? 1e-7 : 1e-6;
    cv::Matx<double, 4, 3> J_fd = cv::Matx<double, 4, 3>::zeros();
    for (int j = 0; j < 3; ++j) {
      Vec3d rp = r0;
      Vec3d rm = r0;
      rp[j] += h;
      rm[j] -= h;
      Quatd qp;
      Quatd qm;
      ASSERT_TRUE(rodrigues_to_quat(rp, qp));
      ASSERT_TRUE(rodrigues_to_quat(rm, qm));
      // Keep local branch consistent with q0.
      qp = quat_align_sign(qp, q0);
      qm = quat_align_sign(qm, q0);
      for (int i = 0; i < 4; ++i) {
        J_fd(i, j) = (qp[i] - qm[i]) / (2.0 * h);
      }
    }

    double max_err = 0;
    for (int i = 0; i < 4; ++i) {
      for (int j = 0; j < 3; ++j) {
        max_err = std::max(max_err, std::abs(J(i, j) - J_fd(i, j)));
      }
    }
    // Near π the map is steeper; allow slightly looser tol.
    const double tol = (cv::norm(r0) > 2.5) ? 5e-5 : 2e-5;
    EXPECT_LT(max_err, tol) << "r=" << r0;
    ev << case_i++ << "," << max_err << "\n";
  }
}

// ---------------------------------------------------------------------------
// C. Map-frame pose vs homogeneous composition
// ---------------------------------------------------------------------------
TEST(VmtMapPoseTransform, C_MapFramePoseTransform)
{
  const Timestamp stamp = seconds_to_timestamp(1.5);
  const Quatd q_MC = quat_from_axis_angle(Vec3d(0.2, 0.5, 0.8), 0.7);
  const CameraPose cam =
    make_camera(stamp, Vec3d(1.2, -0.4, 0.9), q_MC);
  const PoseCandidate cand =
    make_candidate(Vec3d(0.1, -0.25, 0.4), Vec3d(0.3, -0.15, 1.8));

  MapPoseTransformer xform;
  MapMarkerMeasurement m;
  ASSERT_EQ(
    xform.transform(7, stamp, cand, cam, nullptr, m),
    MapTransformStatus::Ok);
  ASSERT_TRUE(m.pose_valid);
  EXPECT_FALSE(m.covariance_valid);
  EXPECT_EQ(m.stamp, stamp);
  EXPECT_EQ(m.marker_id, 7);

  // Independent T_MA = T_MC * T_CA
  cv::Matx33d R_MC;
  cv::Matx33d R_CA;
  ASSERT_TRUE(quat_to_rotation_matrix(cam.q_MC, R_MC));
  R_CA = rvec_to_rot(cand.rvec);
  const Vec3d p_ref = cam.p_MC + R_MC * cand.tvec;
  const cv::Matx33d R_ref = R_MC * R_CA;

  EXPECT_NEAR(cv::norm(m.p_MA - p_ref), 0.0, 1e-12);
  cv::Matx33d R_m;
  ASSERT_TRUE(quat_to_rotation_matrix(m.q_MA, R_m));
  EXPECT_LT(rotation_geodesic_deg(R_ref, R_m), 1e-8);
}

// ---------------------------------------------------------------------------
// D. Complete 7×6 G vs finite differences
// ---------------------------------------------------------------------------
TEST(VmtMapPoseTransform, D_CompleteTransformJacobian)
{
  const Timestamp stamp = seconds_to_timestamp(2.0);
  const CameraPose cam = make_camera(
    stamp,
    Vec3d(-0.5, 0.8, 1.1),
    quat_from_axis_angle(Vec3d(0, 1, 0.2), 0.55));
  const Vec3d r0(0.2, -0.15, 0.35);
  const Vec3d t0(0.25, 0.1, 2.0);

  Quatd q_CA;
  cv::Matx33d R_MC;
  ASSERT_TRUE(quat_to_rotation_matrix(cam.q_MC, R_MC));
  cv::Matx<double, 7, 6> G;
  ASSERT_TRUE(
    MapPoseTransformer::build_transform_jacobian(r0, cam.q_MC, R_MC, q_CA, G));

  // Apply product-normalization Jacobian as in production transform().
  Quatd q_prod = quat_multiply(cam.q_MC, q_CA);
  Quatd q_MA;
  ASSERT_TRUE(quat_normalize(q_prod, q_MA));
  {
    const double n = cv::norm(q_prod);
    cv::Matx44d Jn = cv::Matx44d::eye() * (1.0 / n);
    for (int i = 0; i < 4; ++i) {
      for (int j = 0; j < 4; ++j) {
        Jn(i, j) -= (q_MA[i] * q_MA[j]) / n;
      }
    }
    for (int col = 0; col < 3; ++col) {
      cv::Vec4d col_g(G(3, col), G(4, col), G(5, col), G(6, col));
      const cv::Vec4d col_n = Jn * col_g;
      G(3, col) = col_n(0);
      G(4, col) = col_n(1);
      G(5, col) = col_n(2);
      G(6, col) = col_n(3);
    }
  }

  const double h = 1e-7;
  cv::Matx<double, 7, 6> G_fd = cv::Matx<double, 7, 6>::zeros();
  cv::Vec<double, 7> z0;
  ASSERT_TRUE(xi_to_z(r0, t0, cam, z0));
  Quatd q_ref(z0(3), z0(4), z0(5), z0(6));

  for (int j = 0; j < 6; ++j) {
    Vec3d rp = r0;
    Vec3d rm = r0;
    Vec3d tp = t0;
    Vec3d tm = t0;
    if (j < 3) {
      rp[j] += h;
      rm[j] -= h;
    } else {
      tp[j - 3] += h;
      tm[j - 3] -= h;
    }
    cv::Vec<double, 7> zp;
    cv::Vec<double, 7> zm;
    ASSERT_TRUE(xi_to_z(rp, tp, cam, zp, &q_ref));
    ASSERT_TRUE(xi_to_z(rm, tm, cam, zm, &q_ref));
    for (int i = 0; i < 7; ++i) {
      G_fd(i, j) = (zp(i) - zm(i)) / (2.0 * h);
    }
  }

  double max_err = 0;
  for (int i = 0; i < 7; ++i) {
    for (int j = 0; j < 6; ++j) {
      max_err = std::max(max_err, std::abs(G(i, j) - G_fd(i, j)));
    }
  }
  EXPECT_LT(max_err, 5e-5);

  std::ofstream ev(evidence_path("jacobian_G_fd.csv"));
  ev << "i,j,G,G_fd,abs_err\n";
  for (int i = 0; i < 7; ++i) {
    for (int j = 0; j < 6; ++j) {
      ev << i << "," << j << "," << G(i, j) << "," << G_fd(i, j) << ","
         << std::abs(G(i, j) - G_fd(i, j)) << "\n";
    }
  }
}

// ---------------------------------------------------------------------------
// E. Covariance transformation vs independent G Σ Gᵀ
// ---------------------------------------------------------------------------
TEST(VmtMapPoseTransform, E_CovarianceTransformation)
{
  const Timestamp stamp = seconds_to_timestamp(3.0);
  const CameraPose cam = make_camera(
    stamp, Vec3d(0.5, 0.2, 0.3),
    quat_from_axis_angle(Vec3d(1, 0.1, 0), 0.4));
  const PoseCandidate cand =
    make_candidate(Vec3d(0.05, -0.08, 0.12), Vec3d(0.1, -0.05, 1.5));
  const cv::Matx66d Sigma = make_spd_sigma_with_cross();
  // Ensure cross-terms nonzero.
  ASSERT_GT(std::abs(Sigma(0, 3)), 0.0);

  PnpCovarianceResult cov = make_valid_cov(Sigma);
  MapPoseTransformer xform;
  MapMarkerMeasurement m;
  ASSERT_EQ(
    xform.transform(1, stamp, cand, cam, &cov, m), MapTransformStatus::Ok);
  ASSERT_TRUE(m.covariance_valid);

  cv::Matx33d R_MC;
  ASSERT_TRUE(quat_to_rotation_matrix(cam.q_MC, R_MC));
  Quatd q_CA;
  cv::Matx<double, 7, 6> G;
  ASSERT_TRUE(
    MapPoseTransformer::build_transform_jacobian(
      cand.rvec, cam.q_MC, R_MC, q_CA, G));
  Quatd q_prod = quat_multiply(cam.q_MC, q_CA);
  Quatd q_MA;
  ASSERT_TRUE(quat_normalize(q_prod, q_MA));
  {
    const double n = cv::norm(q_prod);
    cv::Matx44d Jn = cv::Matx44d::eye() * (1.0 / n);
    for (int i = 0; i < 4; ++i) {
      for (int j = 0; j < 4; ++j) {
        Jn(i, j) -= (q_MA[i] * q_MA[j]) / n;
      }
    }
    for (int col = 0; col < 3; ++col) {
      cv::Vec4d col_g(G(3, col), G(4, col), G(5, col), G(6, col));
      const cv::Vec4d col_n = Jn * col_g;
      G(3, col) = col_n(0);
      G(4, col) = col_n(1);
      G(5, col) = col_n(2);
      G(6, col) = col_n(3);
    }
  }
  cv::Matx<double, 7, 7> R_ref = G * Sigma * G.t();
  R_ref = 0.5 * (R_ref + R_ref.t());

  double max_err = 0;
  for (int i = 0; i < 7; ++i) {
    for (int j = 0; j < 7; ++j) {
      max_err = std::max(max_err, std::abs(m.covariance(i, j) - R_ref(i, j)));
    }
  }
  EXPECT_LT(max_err, 1e-12);
  // Cross blocks preserved.
  EXPECT_GT(std::abs(m.covariance(0, 3)) + std::abs(m.covariance(1, 4)), 0.0);

  write_mat77_csv(
    evidence_path("covariance_RM_example.csv"),
    m.covariance,
    "R_M = G Sigma_PnP G^T example with cross-terms");
}

// ---------------------------------------------------------------------------
// F. Covariance properties
// ---------------------------------------------------------------------------
TEST(VmtMapPoseTransform, F_CovarianceProperties)
{
  const Timestamp stamp = seconds_to_timestamp(4.0);
  const CameraPose cam = make_camera(
    stamp, Vec3d(0, 0, 0.5), quat_from_axis_angle(Vec3d(0, 0, 1), 0.3));
  const PoseCandidate cand =
    make_candidate(Vec3d(0.2, 0.1, -0.15), Vec3d(0, 0, 2.0));
  PnpCovarianceResult cov = make_valid_cov(make_spd_sigma_with_cross());

  MapMarkerMeasurement m;
  ASSERT_EQ(
    MapPoseTransformer().transform(2, stamp, cand, cam, &cov, m),
    MapTransformStatus::Ok);

  // Symmetry
  for (int i = 0; i < 7; ++i) {
    for (int j = 0; j < 7; ++j) {
      EXPECT_NEAR(m.covariance(i, j), m.covariance(j, i), 1e-12);
      EXPECT_TRUE(std::isfinite(m.covariance(i, j)));
    }
  }
  EXPECT_TRUE(mat77_psd(m.covariance, 1e-9));

  const double radial = radial_null_norm(m.covariance, m.q_MA);
  EXPECT_LT(radial, 1e-8);

  const int rank = numerical_rank77(m.covariance, 1e-8);
  // Rank-deficient expected (≤ 6). Do not fail on deficiency.
  EXPECT_LE(rank, 6);
  EXPECT_GE(rank, 5);

  std::ofstream ev(evidence_path("covariance_eigen_radial.csv"));
  ev << "eigenvalue_index,eigenvalue,radial_null_norm,numerical_rank\n";
  cv::Mat evals;
  cv::eigen(cv::Mat(0.5 * (m.covariance + m.covariance.t())), evals);
  for (int i = 0; i < 7; ++i) {
    ev << i << "," << evals.at<double>(i) << "," << radial << "," << rank
       << "\n";
  }
}

// ---------------------------------------------------------------------------
// G. Quaternion sign equivalence
// ---------------------------------------------------------------------------
TEST(VmtMapPoseTransform, G_QuaternionSignEquivalence)
{
  const Timestamp stamp = seconds_to_timestamp(5.0);
  const Quatd q_base = quat_from_axis_angle(Vec3d(0.3, 0.4, 0.1), 0.6);
  CameraPose cam_pos = make_camera(stamp, Vec3d(1, 2, 0.5), q_base);
  CameraPose cam_neg = cam_pos;
  cam_neg.q_MC =
    Quatd(-q_base[0], -q_base[1], -q_base[2], -q_base[3]);

  const PoseCandidate cand =
    make_candidate(Vec3d(0.1, 0.2, 0.05), Vec3d(0.2, 0, 1.2));
  PnpCovarianceResult cov = make_valid_cov(make_spd_sigma_with_cross());

  MapMarkerMeasurement m_pos;
  MapMarkerMeasurement m_neg;
  MapPoseTransformer xform;
  ASSERT_EQ(
    xform.transform(3, stamp, cand, cam_pos, &cov, m_pos),
    MapTransformStatus::Ok);
  ASSERT_EQ(
    xform.transform(3, stamp, cand, cam_neg, &cov, m_neg),
    MapTransformStatus::Ok);

  EXPECT_NEAR(cv::norm(m_pos.p_MA - m_neg.p_MA), 0.0, 1e-12);
  EXPECT_LT(quat_angle_deg(m_pos.q_MA, m_neg.q_MA), 1e-8);

  // Flip m_pos quaternion to match m_neg branch and transform covariance.
  MapMarkerMeasurement m_flip = m_pos;
  // Align: if dots negative, flip.
  const double dot =
    m_pos.q_MA[0] * m_neg.q_MA[0] + m_pos.q_MA[1] * m_neg.q_MA[1] +
    m_pos.q_MA[2] * m_neg.q_MA[2] + m_pos.q_MA[3] * m_neg.q_MA[3];
  if (dot < 0.0) {
    ASSERT_TRUE(flip_measurement_quaternion_sign(m_flip));
  }
  double cov_err = 0;
  for (int i = 0; i < 7; ++i) {
    for (int j = 0; j < 7; ++j) {
      cov_err =
        std::max(cov_err, std::abs(m_flip.covariance(i, j) - m_neg.covariance(i, j)));
    }
  }
  EXPECT_LT(cov_err, 1e-10);
}

// ---------------------------------------------------------------------------
// H. Multiple IPPE candidates
// ---------------------------------------------------------------------------
TEST(VmtMapPoseTransform, H_AlternativePnPCandidates)
{
  const CameraCalibration calib = make_calib();
  const double side = 0.2;
  // Near-planar ambiguous viewpoint.
  const Vec3d r_gt(0.05, 0.8, 0.05);
  const Vec3d t_gt(0.0, 0.0, 1.5);
  MarkerObservation obs = project_observation(11, side, r_gt, t_gt, calib);

  SquareMarkerPnp pnp;
  MarkerPoseResult pose;
  ASSERT_EQ(pnp.localize(obs, calib, side, pose), LocalizeStatus::Ok);
  const int n_valid = count_valid_candidates(pose);
  ASSERT_GE(n_valid, 1);

  ImageNoiseModel noise;
  noise.sigma_u_px = 0.5;
  PnpCovarianceEstimator cov_est;
  std::vector<PnpCovarianceResult> covs(pose.candidates.size());
  for (std::size_t i = 0; i < pose.candidates.size(); ++i) {
    if (pose.candidates[i].geometrically_valid) {
      cov_est.estimate(pose.candidates[i], calib, side, noise, covs[i]);
    }
  }

  const Timestamp stamp = seconds_to_timestamp(6.0);
  const CameraPose cam =
    make_camera(stamp, Vec3d(0.1, 0.2, 0.3), quat_identity());

  std::vector<MapMarkerMeasurement> outs;
  MapPoseTransformer().transform_all_valid(pose, stamp, cam, &covs, outs);
  EXPECT_EQ(static_cast<int>(outs.size()), n_valid);
  for (const auto & m : outs) {
    EXPECT_TRUE(m.pose_valid);
    EXPECT_EQ(m.marker_id, 11);
  }
}

// ---------------------------------------------------------------------------
// I. Invalid inputs
// ---------------------------------------------------------------------------
TEST(VmtMapPoseTransform, I_InvalidInputs)
{
  const Timestamp stamp = seconds_to_timestamp(7.0);
  CameraPose cam = make_camera(stamp, Vec3d(0, 0, 0), quat_identity());
  PoseCandidate cand = make_candidate(Vec3d(0, 0, 0), Vec3d(0, 0, 1));
  MapPoseTransformer xform;
  MapMarkerMeasurement m;

  PoseCandidate bad = cand;
  bad.geometrically_valid = false;
  EXPECT_EQ(
    xform.transform(1, stamp, bad, cam, nullptr, m),
    MapTransformStatus::InvalidPnPPose);
  EXPECT_FALSE(m.pose_valid);

  CameraPose cam_bad_stamp = cam;
  cam_bad_stamp.stamp = stamp + 1;
  EXPECT_EQ(
    xform.transform(1, stamp, cand, cam_bad_stamp, nullptr, m),
    MapTransformStatus::InvalidTimestamp);

  CameraPose cam_bad_q = cam;
  cam_bad_q.q_MC = Quatd(0, 0, 0, 0);
  EXPECT_EQ(
    xform.transform(1, stamp, cand, cam_bad_q, nullptr, m),
    MapTransformStatus::InvalidCameraPose);

  // Invalid covariance: pose remains valid, covariance_valid false.
  PnpCovarianceResult bad_cov;
  bad_cov.status = CovarianceStatus::RankDeficient;
  bad_cov.covariance_valid = false;
  ASSERT_EQ(
    xform.transform(1, stamp, cand, cam, &bad_cov, m),
    MapTransformStatus::Ok);
  EXPECT_TRUE(m.pose_valid);
  EXPECT_FALSE(m.covariance_valid);
  // Covariance matrix left zero — not silently filled with artificial noise.
  EXPECT_NEAR(cv::norm(m.covariance), 0.0, 0.0);
}

// ---------------------------------------------------------------------------
// Additional map-frame position measurement uncertainty (A8c2)
// ---------------------------------------------------------------------------
TEST(VmtMapPoseTransform, AdditionalPositionNoiseCovariance)
{
  const Timestamp stamp = seconds_to_timestamp(8.0);
  // Tilted camera: map X/Y/Z mix the camera axes, so a term added in the wrong
  // frame would show up off the map diagonal.
  const CameraPose cam = make_camera(
    stamp, Vec3d(1, -2, 12), quat_from_axis_angle(Vec3d(1, 0.4, -0.2), 2.6));
  const PoseCandidate cand =
    make_candidate(Vec3d(0.3, -0.2, 0.5), Vec3d(0.4, -0.3, 9.0));
  const PnpCovarianceResult cov = make_valid_cov(make_spd_sigma_with_cross());
  MapMarkerMeasurement ref;
  MapPoseTransformer().transform(1, stamp, cand, cam, &cov, ref);
  ASSERT_TRUE(ref.covariance_valid);
  double cross = 0.0;
  for (int i = 0; i < 3; ++i) {
    for (int j = 3; j < 7; ++j) {cross += std::abs(ref.covariance(i, j));}
  }
  ASSERT_GT(cross, 1e-6);

  for (const AdditionalPositionNoise n : {
      AdditionalPositionNoise{0.0, 0.0}, AdditionalPositionNoise{0.5, 0.0},
      AdditionalPositionNoise{0.0, 0.3}, AdditionalPositionNoise{0.5, 0.3}})
  {
    MapMarkerMeasurement m;
    ASSERT_EQ(
      MapPoseTransformer(n).transform(1, stamp, cand, cam, &cov, m),
      MapTransformStatus::Ok);
    ASSERT_TRUE(m.covariance_valid);
    EXPECT_EQ(m.p_MA, ref.p_MA);
    EXPECT_EQ(m.q_MA, ref.q_MA);
    const double add[7] = {n.xy_m * n.xy_m, n.xy_m * n.xy_m, n.z_m * n.z_m};
    for (int i = 0; i < 7; ++i) {
      for (int j = 0; j < 7; ++j) {
        // Exact: untouched entries must be bit-identical.
        EXPECT_EQ(
          m.covariance(i, j), ref.covariance(i, j) + (i == j ? add[i] : 0.0))
          << i << "," << j;
        EXPECT_EQ(m.covariance(i, j), m.covariance(j, i));
      }
    }
    EXPECT_TRUE(mat77_psd(m.covariance, 1e-9));
    EXPECT_LT(radial_null_norm(m.covariance, m.q_MA), 1e-8);
  }
}

TEST(VmtMapPoseTransform, AdditionalPositionNoiseInvalid)
{
  const Timestamp stamp = seconds_to_timestamp(8.0);
  const CameraPose cam = make_camera(stamp, Vec3d(0, 0, 0), quat_identity());
  const PoseCandidate cand = make_candidate(Vec3d(0, 0, 0.1), Vec3d(0, 0, 2));
  const PnpCovarianceResult good = make_valid_cov(make_spd_sigma_with_cross());
  MapMarkerMeasurement m;

  EXPECT_TRUE(validate_additional_position_noise({0.0, 0.0}));
  EXPECT_TRUE(validate_additional_position_noise({0.5, 0.1}));
  const double nan = std::nan("");
  for (const AdditionalPositionNoise n : {
      AdditionalPositionNoise{-0.1, 0}, AdditionalPositionNoise{0, -0.1},
      AdditionalPositionNoise{nan, 0}, AdditionalPositionNoise{0, nan},
      AdditionalPositionNoise{HUGE_VAL, 0}, AdditionalPositionNoise{0, HUGE_VAL}})
  {
    std::string msg;
    EXPECT_FALSE(validate_additional_position_noise(n, &msg));
    EXPECT_FALSE(msg.empty());
    MapPoseTransformer(n).transform(1, stamp, cand, cam, &good, m);
    EXPECT_TRUE(m.pose_valid);
    EXPECT_FALSE(m.covariance_valid);
  }

  // Invalid visual covariance stays invalid: flagged, missing, and indefinite
  // in a direction the added variance would otherwise cover.
  const MapPoseTransformer noisy({0.5, 0.5});
  PnpCovarianceResult flagged = good;
  flagged.covariance_valid = false;
  PnpCovarianceResult indefinite = good;
  indefinite.covariance(3, 3) = -0.01;
  for (const PnpCovarianceResult * bad :
    {static_cast<const PnpCovarianceResult *>(nullptr),
      static_cast<const PnpCovarianceResult *>(&flagged),
      static_cast<const PnpCovarianceResult *>(&indefinite)})
  {
    ASSERT_EQ(
      noisy.transform(1, stamp, cand, cam, bad, m), MapTransformStatus::Ok);
    EXPECT_TRUE(m.pose_valid);
    EXPECT_FALSE(m.covariance_valid);
    EXPECT_EQ(cv::norm(m.covariance), 0.0);
  }
}

// ---------------------------------------------------------------------------
// J. End-to-end geometric pipeline
// ---------------------------------------------------------------------------
TEST(VmtMapPoseTransform, J_EndToEndGeometricPipeline)
{
  const CameraCalibration calib = make_calib();
  const double side = 0.25;
  const Timestamp stamp = seconds_to_timestamp(10.0);

  // Vehicle + nontrivial optical→FLU extrinsics:
  //   optical x (right) → body −y, optical y (down) → body −z,
  //   optical z (fwd) → body +x, plus a small pitch about body Y.
  CameraExtrinsics ext;
  ext.p_BC = Vec3d(0.12, -0.03, 0.05);
  {
    const cv::Matx33d R_opt_to_flu(
      0, 0, 1,
      -1, 0, 0,
      0, -1, 0);
    cv::Mat rvec;
    cv::Rodrigues(cv::Mat(R_opt_to_flu), rvec);
    Quatd q_base;
    ASSERT_TRUE(rodrigues_to_quat(
      Vec3d(rvec.at<double>(0), rvec.at<double>(1), rvec.at<double>(2)),
      q_base));
    const Quatd q_pitch =
      quat_from_axis_angle(Vec3d(0, 1, 0), -8.0 * CV_PI / 180.0);
    ext.q_BC = quat_multiply(q_pitch, q_base);
    ASSERT_TRUE(quat_normalize(ext.q_BC, ext.q_BC));
  }

  CameraPoseQuery query;
  query.set_extrinsics(ext);

  struct Case
  {
    int id;
    Vec3d p_MB;
    Quatd q_MB;
    Vec3d p_MA_gt;
    Quatd q_MA_gt;
  };

  // Markers placed ahead of the vehicle (+X) at similar altitude so the
  // forward-looking optical camera sees them with positive depth.
  const std::vector<Case> cases = {
    {21,
      Vec3d(0.0, 0.0, 1.0),
      quat_identity(),
      Vec3d(2.0, 0.15, 0.95),
      quat_from_axis_angle(Vec3d(0, 1, 0), 90.0 * CV_PI / 180.0)},
    {22,
      Vec3d(1.0, -0.5, 1.2),
      quat_from_axis_angle(Vec3d(0, 0, 1), 30.0 * CV_PI / 180.0),
      Vec3d(3.2, 0.2, 1.15),
      quat_from_axis_angle(Vec3d(0, 1, 0), 85.0 * CV_PI / 180.0)},
  };

  std::ofstream ev(evidence_path("e2e_geometric.csv"));
  ev << "marker_id,view,pos_err_m,rot_err_deg,pose_valid,cov_valid\n";

  SquareMarkerPnp pnp;
  PnpCovarianceEstimator cov_est;
  ImageNoiseModel noise;
  noise.sigma_u_px = 0.5;
  MapPoseTransformer xform;

  auto build_t_ca = [](
                      const CameraPose & cam,
                      const Vec3d & p_MA,
                      const Quatd & q_MA,
                      Vec3d & r_CA_out,
                      Vec3d & t_CA_out,
                      cv::Matx33d & R_CA_out) {
    cv::Matx33d R_MC;
    cv::Matx33d R_MA;
    EXPECT_TRUE(quat_to_rotation_matrix(cam.q_MC, R_MC));
    EXPECT_TRUE(quat_to_rotation_matrix(q_MA, R_MA));
    R_CA_out = R_MC.t() * R_MA;
    t_CA_out = R_MC.t() * (p_MA - cam.p_MC);
    cv::Mat rvec_mat;
    cv::Rodrigues(cv::Mat(R_CA_out), rvec_mat);
    r_CA_out = Vec3d(
      rvec_mat.at<double>(0), rvec_mat.at<double>(1), rvec_mat.at<double>(2));
  };

  auto run_view = [&](
                    const Case & cs,
                    Timestamp view_stamp,
                    const Vec3d & p_MB,
                    const Quatd & q_MB,
                    int view_id) {
    query.navigation().positions().clear();
    query.navigation().attitudes().clear();
    ASSERT_EQ(
      query.navigation().insert_position({view_stamp, p_MB}),
      NavInsertStatus::Ok);
    ASSERT_EQ(
      query.navigation().insert_attitude({view_stamp, q_MB}),
      NavInsertStatus::Ok);

    CameraPose cam;
    ASSERT_EQ(query.query(view_stamp, cam), NavQueryStatus::Ok);

    Vec3d r_CA;
    Vec3d t_CA;
    cv::Matx33d R_CA;
    build_t_ca(cam, cs.p_MA_gt, cs.q_MA_gt, r_CA, t_CA, R_CA);

    // Analytical camera-relative pose must recover map GT exactly.
    PoseCandidate analytical = make_candidate(r_CA, t_CA);
    MapMarkerMeasurement m_an;
    ASSERT_EQ(
      xform.transform(cs.id, view_stamp, analytical, cam, nullptr, m_an),
      MapTransformStatus::Ok);
    EXPECT_LT(cv::norm(m_an.p_MA - cs.p_MA_gt), 1e-9);
    EXPECT_LT(quat_angle_deg(m_an.q_MA, cs.q_MA_gt), 1e-6);

    MarkerObservation obs =
      project_observation(cs.id, side, r_CA, t_CA, calib);
    MarkerPoseResult pose;
    ASSERT_EQ(pnp.localize(obs, calib, side, pose), LocalizeStatus::Ok);
    ASSERT_GE(count_valid_candidates(pose), 1);

    // Transform every valid PnP candidate; require at least one near GT
    // (planar ambiguity may yield an alternate branch).
    double best_pos = 1e300;
    double best_rot = 1e300;
    bool any_cov = false;
    bool found = false;
    for (std::size_t i = 0; i < pose.candidates.size(); ++i) {
      const auto & c = pose.candidates[i];
      if (!c.geometrically_valid) {
        continue;
      }
      PnpCovarianceResult cov;
      cov_est.estimate(c, calib, side, noise, cov);
      MapMarkerMeasurement m;
      ASSERT_EQ(
        xform.transform(cs.id, view_stamp, c, cam, &cov, m),
        MapTransformStatus::Ok);
      ASSERT_TRUE(m.pose_valid);
      any_cov = any_cov || m.covariance_valid;
      const double pos_err = cv::norm(m.p_MA - cs.p_MA_gt);
      const double rot_err = quat_angle_deg(m.q_MA, cs.q_MA_gt);
      if (pos_err < best_pos) {
        best_pos = pos_err;
        best_rot = rot_err;
      }
      if (pos_err < 1e-2 && rot_err < 1.0) {
        found = true;
      }
    }
    EXPECT_TRUE(found) << "no PnP candidate recovered map GT for marker "
                       << cs.id << " view " << view_id;
    EXPECT_TRUE(any_cov);
    ev << cs.id << "," << view_id << "," << best_pos << "," << best_rot
       << ",1," << (any_cov ? 1 : 0) << "\n";
  };

  for (const Case & cs : cases) {
    run_view(cs, stamp, cs.p_MB, cs.q_MB, 0);
  }

  // Second viewpoint for marker 21.
  {
    const Case & cs = cases[0];
    const Timestamp stamp2 = seconds_to_timestamp(10.05);
    const Vec3d p_MB2(0.3, 0.2, 1.05);
    const Quatd q_MB2 =
      quat_from_axis_angle(Vec3d(0, 0, 1), 10.0 * CV_PI / 180.0);
    run_view(cs, stamp2, p_MB2, q_MB2, 1);
  }
}

// ---------------------------------------------------------------------------
// Monte Carlo covariance transformation validation
// ---------------------------------------------------------------------------
TEST(VmtMapPoseTransform, MonteCarloCovarianceTransform)
{
  const Timestamp stamp = seconds_to_timestamp(20.0);
  const CameraPose cam = make_camera(
    stamp, Vec3d(0.4, -0.2, 0.8),
    quat_from_axis_angle(Vec3d(0.1, 0.7, 0.2), 0.45));
  const Vec3d r0(0.12, -0.08, 0.2);
  const Vec3d t0(0.15, -0.05, 1.7);

  auto run_mc = [&](
                  const cv::Matx66d & Sigma,
                  int n_samples,
                  const std::string & tag,
                  double * frobenius_rel_out) {
    PoseCandidate cand = make_candidate(r0, t0);
    PnpCovarianceResult cov = make_valid_cov(Sigma);
    MapMarkerMeasurement m0;
    ASSERT_EQ(
      MapPoseTransformer().transform(0, stamp, cand, cam, &cov, m0),
      MapTransformStatus::Ok);
    ASSERT_TRUE(m0.covariance_valid);

    // Cholesky-like factor via eigen for sampling: Σ = V diag(λ) Vᵀ
    cv::Mat evals;
    cv::Mat evecs;
    cv::eigen(cv::Mat(0.5 * (Sigma + Sigma.t())), evals, evecs);
    cv::Matx66d L = cv::Matx66d::zeros();
    for (int i = 0; i < 6; ++i) {
      const double lam = std::max(0.0, evals.at<double>(i));
      const double s = std::sqrt(lam);
      for (int j = 0; j < 6; ++j) {
        // OpenCV eigen rows are eigenvectors.
        L(j, i) = evecs.at<double>(i, j) * s;
      }
    }

    std::mt19937 rng(42);
    std::normal_distribution<double> N(0.0, 1.0);

    cv::Matx<double, 7, 7> emp = cv::Matx<double, 7, 7>::zeros();
    for (int n = 0; n < n_samples; ++n) {
      cv::Vec<double, 6> z;
      for (int i = 0; i < 6; ++i) {
        z(i) = N(rng);
      }
      const cv::Vec<double, 6> dxi = L * z;
      Vec3d r = r0;
      Vec3d t = t0;
      for (int i = 0; i < 3; ++i) {
        r[i] += dxi(i);
        t[i] += dxi(i + 3);
      }
      cv::Vec<double, 7> z_pert;
      ASSERT_TRUE(xi_to_z(r, t, cam, z_pert, &m0.q_MA));
      cv::Vec<double, 7> err;
      err(0) = z_pert(0) - m0.p_MA[0];
      err(1) = z_pert(1) - m0.p_MA[1];
      err(2) = z_pert(2) - m0.p_MA[2];
      err(3) = z_pert(3) - m0.q_MA[0];
      err(4) = z_pert(4) - m0.q_MA[1];
      err(5) = z_pert(5) - m0.q_MA[2];
      err(6) = z_pert(6) - m0.q_MA[3];
      emp += err * err.t();
    }
    emp *= (1.0 / static_cast<double>(n_samples));

    double num = 0;
    double den = 0;
    for (int i = 0; i < 7; ++i) {
      for (int j = 0; j < 7; ++j) {
        const double d = emp(i, j) - m0.covariance(i, j);
        num += d * d;
        den += m0.covariance(i, j) * m0.covariance(i, j);
      }
    }
    *frobenius_rel_out = std::sqrt(num) / std::max(1e-30, std::sqrt(den));

    write_mat77_csv(
      evidence_path("mc_" + tag + "_analytical.csv"),
      m0.covariance,
      "analytical R_M (" + tag + ")");
    write_mat77_csv(
      evidence_path("mc_" + tag + "_empirical.csv"),
      emp,
      "empirical R_M (" + tag + ")");
  };

  // Small well-conditioned.
  cv::Matx66d S_small = cv::Matx66d::eye() * 1e-6;
  S_small(0, 0) = 4e-6;
  S_small(3, 3) = 1e-6;
  double rel_small = 0;
  run_mc(S_small, 4000, "small", &rel_small);
  EXPECT_LT(rel_small, 0.15);

  // Cross-covariance nontrivial.
  cv::Matx66d S_cross = make_spd_sigma_with_cross() * 0.05;
  double rel_cross = 0;
  run_mc(S_cross, 4000, "cross", &rel_cross);
  EXPECT_LT(rel_cross, 0.25);

  // Larger uncertainty — characterize first-order limits (no hard fail).
  cv::Matx66d S_large = make_spd_sigma_with_cross() * 4.0;
  double rel_large = 0;
  run_mc(S_large, 4000, "large", &rel_large);

  std::ofstream sum(evidence_path("monte_carlo_summary.csv"));
  sum << "case,frobenius_rel_err\n";
  sum << "small," << rel_small << "\n";
  sum << "cross," << rel_cross << "\n";
  sum << "large," << rel_large << "\n";
}
