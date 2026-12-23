// Geometry-dependent PnP covariance tests + sensitivity / Monte Carlo
// investigations (VMT-IMPL-A3b).

#include "camera_calibration.hpp"
#include "marker_geometry.hpp"
#include "pnp_covariance.hpp"
#include "square_marker_pnp.hpp"

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <string>
#include <vector>

using namespace vmt;

namespace
{

CameraCalibration make_calib(
  double fx = 600, double fy = 600, double cx = 320, double cy = 240,
  const std::vector<double> & dist = {},
  DistortionModel model = DistortionModel::None)
{
  CameraCalibration c;
  c.K = cv::Matx33d(fx, 0, cx, 0, fy, cy, 0, 0, 1);
  c.dist_coeffs = dist;
  c.distortion_model =
    dist.empty() ? DistortionModel::None : DistortionModel::PinholeRadTan;
  if (model != DistortionModel::None && !dist.empty()) {
    c.distortion_model = model;
  }
  c.image_width = 640;
  c.image_height = 480;
  return c;
}

cv::Vec3d rot_to_rvec(const cv::Matx33d & R)
{
  cv::Mat rvec;
  cv::Rodrigues(cv::Mat(R), rvec);
  return cv::Vec3d(rvec.at<double>(0), rvec.at<double>(1), rvec.at<double>(2));
}

cv::Matx33d rvec_to_rot(const cv::Vec3d & rvec)
{
  cv::Mat R;
  cv::Rodrigues(rvec, R);
  cv::Matx33d out;
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      out(r, c) = R.at<double>(r, c);
    }
  }
  return out;
}

cv::Matx33d rot_x(double rad)
{
  const double c = std::cos(rad);
  const double s = std::sin(rad);
  return cv::Matx33d(1, 0, 0, 0, c, -s, 0, s, c);
}

cv::Matx33d rot_y(double rad)
{
  const double c = std::cos(rad);
  const double s = std::sin(rad);
  return cv::Matx33d(c, 0, s, 0, 1, 0, -s, 0, c);
}

MarkerObservation project_obs(
  int id, double side, const cv::Vec3d & rvec, const cv::Vec3d & tvec,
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

PoseCandidate localize_preferred(
  const MarkerObservation & obs, const CameraCalibration & calib, double L)
{
  SquareMarkerPnp pnp;
  MarkerPoseResult result;
  EXPECT_EQ(pnp.localize(obs, calib, L, result), LocalizeStatus::Ok);
  EXPECT_GE(result.preferred_valid_index, 0);
  return result.candidates[static_cast<std::size_t>(result.preferred_valid_index)];
}

int best_match_index(
  const MarkerPoseResult & result, const cv::Vec3d & r_gt, const cv::Vec3d & t_gt)
{
  const cv::Matx33d R_gt = rvec_to_rot(r_gt);
  int best = -1;
  double score = 1e300;
  for (std::size_t i = 0; i < result.candidates.size(); ++i) {
    const auto & c = result.candidates[i];
    if (!c.geometrically_valid) {
      continue;
    }
    const cv::Vec3d dt = c.tvec - t_gt;
    const cv::Matx33d Re = R_gt.t() * rvec_to_rot(c.rvec);
    const double tr = Re(0, 0) + Re(1, 1) + Re(2, 2);
    const double ang =
      std::abs(std::acos(std::max(-1.0, std::min(1.0, 0.5 * (tr - 1.0)))));
    const double s = std::sqrt(dt.dot(dt)) + 0.01 * ang;
    if (s < score) {
      score = s;
      best = static_cast<int>(i);
    }
  }
  return best;
}

bool is_psd(const cv::Matx66d & S, double tol = 1e-9)
{
  cv::Mat evals;
  cv::eigen(cv::Mat(S), evals);
  for (int i = 0; i < evals.rows; ++i) {
    if (evals.at<double>(i) < -tol) {
      return false;
    }
  }
  return true;
}

double max_abs_sym_err(const cv::Matx66d & S)
{
  double m = 0.0;
  for (int r = 0; r < 6; ++r) {
    for (int c = 0; c < 6; ++c) {
      m = std::max(m, std::abs(S(r, c) - S(c, r)));
    }
  }
  return m;
}

// Independent reference: Σ = σ² (JᵀJ)^{-1} via LU on normal matrix (not SVD).
bool reference_covariance_normal_eq(
  const cv::Matx<double, 8, 6> & J, double sigma_u, cv::Matx66d & out)
{
  cv::Mat Jmat(J);
  cv::Mat JtJ = Jmat.t() * Jmat;
  cv::Mat JtJ_inv;
  if (cv::invert(JtJ, JtJ_inv, cv::DECOMP_LU) == 0) {
    return false;
  }
  const double s2 = sigma_u * sigma_u;
  cv::Mat Sigma = s2 * JtJ_inv;
  for (int r = 0; r < 6; ++r) {
    for (int c = 0; c < 6; ++c) {
      out(r, c) = Sigma.at<double>(r, c);
    }
  }
  out = 0.5 * (out + out.t());
  return true;
}

#ifdef VMT_EVIDENCE_DIR
std::string evidence_path(const std::string & name)
{
  return std::string(VMT_EVIDENCE_DIR) + "/" + name;
}
#else
std::string evidence_path(const std::string & name)
{
  return name;
}
#endif

}  // namespace

TEST(VmtPnpCovariance, A_ProjectionJacobianFiniteDiff)
{
  const CameraCalibration calib = make_calib(
    580, 590, 310, 235, {-0.2, 0.05, 0.001, -0.0005, 0.0},
    DistortionModel::PinholeRadTan);
  constexpr double L = 0.4;
  const cv::Vec3d rvec = rot_to_rvec(rot_x(0.2) * rot_y(-0.15));
  const cv::Vec3d tvec(0.05, -0.03, 1.8);

  PoseCandidate cand;
  cand.rvec = rvec;
  cand.tvec = tvec;
  cand.geometrically_valid = true;

  PnpCovarianceEstimator est;
  ImageNoiseModel noise;
  PnpCovarianceResult cov;
  ASSERT_EQ(est.estimate(cand, calib, L, noise, cov), CovarianceStatus::Ok);
  ASSERT_TRUE(cov.jacobian_valid);

  const auto obj = square_marker_object_points_vec(L);
  const cv::Mat K = cv::Mat(calib.K);
  const cv::Mat dist = distortion_coeffs_mat(calib);

  auto project_xi = [&](const cv::Vec3d & rv, const cv::Vec3d & tv) {
    std::vector<cv::Point2d> img;
    cv::projectPoints(obj, rv, tv, K, dist, img);
    cv::Matx<double, 8, 1> y;
    for (int i = 0; i < 4; ++i) {
      y(2 * i, 0) = img[static_cast<std::size_t>(i)].x;
      y(2 * i + 1, 0) = img[static_cast<std::size_t>(i)].y;
    }
    return y;
  };

  // Central differences for each of 6 pose parameters.
  const double eps_r = 1e-6;
  const double eps_t = 1e-6;
  cv::Matx<double, 8, 6> Jfd = cv::Matx<double, 8, 6>::zeros();
  for (int p = 0; p < 6; ++p) {
    cv::Vec3d r_p = rvec;
    cv::Vec3d r_m = rvec;
    cv::Vec3d t_p = tvec;
    cv::Vec3d t_m = tvec;
    const double eps = (p < 3) ? eps_r : eps_t;
    if (p < 3) {
      r_p[p] += eps;
      r_m[p] -= eps;
    } else {
      t_p[p - 3] += eps;
      t_m[p - 3] -= eps;
    }
    const auto yp = project_xi(r_p, t_p);
    const auto ym = project_xi(r_m, t_m);
    for (int r = 0; r < 8; ++r) {
      Jfd(r, p) = (yp(r, 0) - ym(r, 0)) / (2.0 * eps);
    }
  }

  double max_rel = 0.0;
  double max_abs = 0.0;
  for (int r = 0; r < 8; ++r) {
    for (int c = 0; c < 6; ++c) {
      const double a = cov.jacobian(r, c);
      const double b = Jfd(r, c);
      max_abs = std::max(max_abs, std::abs(a - b));
      const double denom = std::max(1.0, std::max(std::abs(a), std::abs(b)));
      max_rel = std::max(max_rel, std::abs(a - b) / denom);
    }
  }
  EXPECT_LT(max_abs, 5e-4);
  EXPECT_LT(max_rel, 5e-3);

#ifdef VMT_EVIDENCE_DIR
  std::ofstream out(evidence_path("jacobian_verification.txt"));
  out << "max_abs_diff=" << max_abs << "\nmax_rel_diff=" << max_rel << "\n";
  out << "jacobian_8x6 (OpenCV pose columns):\n" << cv::Mat(cov.jacobian) << "\n";
#endif
}

TEST(VmtPnpCovariance, B_DimensionsOrderingSymmetryPsd)
{
  const CameraCalibration calib = make_calib();
  constexpr double L = 0.5;
  const auto obs = project_obs(
    1, L, rot_to_rvec(rot_y(0.1)), cv::Vec3d(0, 0, 2.0), calib);
  const PoseCandidate cand = localize_preferred(obs, calib, L);

  PnpCovarianceEstimator est;
  ImageNoiseModel noise;
  noise.sigma_u_px = 0.5;
  PnpCovarianceResult cov;
  ASSERT_EQ(est.estimate(cand, calib, L, noise, cov), CovarianceStatus::Ok);
  ASSERT_TRUE(cov.covariance_valid);
  EXPECT_EQ(cov.numerical_rank, 6);
  EXPECT_LT(max_abs_sym_err(cov.covariance), 1e-12);
  EXPECT_TRUE(is_psd(cov.covariance));
  // Ordering check: translation block should respond to σ scaling (spot-check
  // that (3,3) translation variance is positive).
  EXPECT_GT(cov.covariance(3, 3), 0.0);
  EXPECT_GT(cov.covariance(0, 0), 0.0);
}

TEST(VmtPnpCovariance, C_ReferenceNormalEquations)
{
  const CameraCalibration calib = make_calib();
  constexpr double L = 0.35;
  const auto obs = project_obs(
    2, L, rot_to_rvec(rot_x(0.15)), cv::Vec3d(0.02, -0.01, 1.7), calib);
  const PoseCandidate cand = localize_preferred(obs, calib, L);

  PnpCovarianceEstimator est;
  ImageNoiseModel noise;
  noise.sigma_u_px = 0.5;
  PnpCovarianceResult cov;
  ASSERT_EQ(est.estimate(cand, calib, L, noise, cov), CovarianceStatus::Ok);

  cv::Matx66d ref;
  ASSERT_TRUE(reference_covariance_normal_eq(cov.jacobian, noise.sigma_u_px, ref));
  double max_diff = 0.0;
  for (int r = 0; r < 6; ++r) {
    for (int c = 0; c < 6; ++c) {
      max_diff =
        std::max(max_diff, std::abs(cov.covariance(r, c) - ref(r, c)));
    }
  }
  EXPECT_LT(max_diff, 1e-8);

#ifdef VMT_EVIDENCE_DIR
  std::ofstream out(evidence_path("covariance_example_frontal.txt"));
  out << "sigma_u_px=" << noise.sigma_u_px << "\n";
  out << "SVD_covariance:\n" << cv::Mat(cov.covariance) << "\n";
  out << "LU_reference:\n" << cv::Mat(ref) << "\n";
  out << "max_abs_diff=" << max_diff << "\n";
  out << "singular_values=";
  for (double s : cov.singular_values) {
    out << s << " ";
  }
  out << "\ncondition=" << cov.condition_number << "\n";
#endif
}

TEST(VmtPnpCovariance, D_ImageNoiseScaling)
{
  const CameraCalibration calib = make_calib();
  constexpr double L = 0.4;
  const auto obs = project_obs(
    3, L, rot_to_rvec(rot_y(-0.08)), cv::Vec3d(0, 0, 2.2), calib);
  const PoseCandidate cand = localize_preferred(obs, calib, L);

  PnpCovarianceEstimator est;
  ImageNoiseModel n1;
  n1.sigma_u_px = 0.5;
  ImageNoiseModel n2;
  n2.sigma_u_px = 1.0;
  PnpCovarianceResult c1;
  PnpCovarianceResult c2;
  ASSERT_EQ(est.estimate(cand, calib, L, n1, c1), CovarianceStatus::Ok);
  ASSERT_EQ(est.estimate(cand, calib, L, n2, c2), CovarianceStatus::Ok);

  for (int r = 0; r < 6; ++r) {
    for (int c = 0; c < 6; ++c) {
      EXPECT_NEAR(c2.covariance(r, c), 4.0 * c1.covariance(r, c),
        1e-9 * (1.0 + std::abs(c1.covariance(r, c))));
    }
  }
}

TEST(VmtPnpCovariance, E_ObservationDistance)
{
  const CameraCalibration calib = make_calib();
  constexpr double L = 0.5;
  PnpCovarianceEstimator est;
  ImageNoiseModel noise;

  double prev_tz_var = -1.0;
  for (double z : {1.5, 3.0, 6.0}) {
    const auto obs =
      project_obs(4, L, rot_to_rvec(rot_x(0.05)), cv::Vec3d(0, 0, z), calib);
    const PoseCandidate cand = localize_preferred(obs, calib, L);
    PnpCovarianceResult cov;
    ASSERT_EQ(est.estimate(cand, calib, L, noise, cov), CovarianceStatus::Ok);
    const double tz_var = cov.covariance(5, 5);
    EXPECT_GT(tz_var, 0.0);
    if (prev_tz_var > 0.0) {
      // Depth uncertainty should grow with distance for this frontal setup.
      EXPECT_GT(tz_var, prev_tz_var);
    }
    prev_tz_var = tz_var;
  }
}

TEST(VmtPnpCovariance, F_MarkerSize)
{
  const CameraCalibration calib = make_calib();
  PnpCovarianceEstimator est;
  ImageNoiseModel noise;
  const cv::Vec3d tvec(0, 0, 2.5);
  const cv::Vec3d rvec = rot_to_rvec(rot_y(0.1));

  PnpCovarianceResult small_c;
  PnpCovarianceResult large_c;
  {
    constexpr double L = 0.2;
    const auto obs = project_obs(5, L, rvec, tvec, calib);
    ASSERT_EQ(
      est.estimate(localize_preferred(obs, calib, L), calib, L, noise, small_c),
      CovarianceStatus::Ok);
  }
  {
    constexpr double L = 0.8;
    const auto obs = project_obs(5, L, rvec, tvec, calib);
    ASSERT_EQ(
      est.estimate(localize_preferred(obs, calib, L), calib, L, noise, large_c),
      CovarianceStatus::Ok);
  }
  // Larger physical marker → better angular leverage → typically smaller
  // translation variance at fixed distance.
  EXPECT_LT(large_c.covariance(5, 5), small_c.covariance(5, 5));
}

TEST(VmtPnpCovariance, G_OrientationAndDistortion)
{
  PnpCovarianceEstimator est;
  ImageNoiseModel noise;
  constexpr double L = 0.4;

  const CameraCalibration calib0 = make_calib();
  const CameraCalibration calibd = make_calib(
    600, 600, 320, 240, {-0.22, 0.07, 0.0, 0.0, 0.0}, DistortionModel::PinholeRadTan);

  const cv::Vec3d r_oblique = rot_to_rvec(rot_x(0.4) * rot_y(-0.25));
  const cv::Vec3d tvec(0.1, -0.05, 2.0);

  for (const CameraCalibration & calib : {calib0, calibd}) {
    const auto obs = project_obs(6, L, r_oblique, tvec, calib);
    PnpCovarianceResult cov;
    ASSERT_EQ(
      est.estimate(localize_preferred(obs, calib, L), calib, L, noise, cov),
      CovarianceStatus::Ok);
    EXPECT_TRUE(cov.jacobian_valid);
    EXPECT_EQ(cov.numerical_rank, 6);
  }
}

TEST(VmtPnpCovariance, H_AlternativeCandidatesIndependent)
{
  const CameraCalibration calib = make_calib(700, 700, 320, 240);
  constexpr double L = 0.25;
  // Near-frontal → often two IPPE solutions.
  const auto obs =
    project_obs(7, L, cv::Vec3d(0, 0, 0), cv::Vec3d(0, 0, 1.3), calib);

  SquareMarkerPnp pnp;
  MarkerPoseResult result;
  ASSERT_EQ(pnp.localize(obs, calib, L, result), LocalizeStatus::Ok);
  ASSERT_GE(count_valid_candidates(result), 1);

  PnpCovarianceEstimator est;
  ImageNoiseModel noise;
  int n_cov_ok = 0;
  for (const PoseCandidate & c : result.candidates) {
    if (!c.geometrically_valid) {
      continue;
    }
    PnpCovarianceResult cov;
    ASSERT_EQ(est.estimate(c, calib, L, noise, cov), CovarianceStatus::Ok);
    EXPECT_TRUE(cov.covariance_valid);
    ++n_cov_ok;
  }
  EXPECT_GE(n_cov_ok, 1);
  // If two valid poses exist, both get independent covariances (not merged).
  if (count_valid_candidates(result) >= 2) {
    EXPECT_GE(n_cov_ok, 2);
  }
}

TEST(VmtPnpCovariance, I_InvalidAndRankDeficient)
{
  PnpCovarianceEstimator est;
  const CameraCalibration calib = make_calib();
  constexpr double L = 0.3;
  PoseCandidate good;
  good.rvec = cv::Vec3d(0, 0, 0);
  good.tvec = cv::Vec3d(0, 0, 2);
  good.geometrically_valid = true;

  ImageNoiseModel bad_noise;
  bad_noise.sigma_u_px = 0.0;
  PnpCovarianceResult cov;
  EXPECT_EQ(
    est.estimate(good, calib, L, bad_noise, cov), CovarianceStatus::InvalidNoise);
  EXPECT_FALSE(cov.covariance_valid);
  // Must not look like zero uncertainty.
  EXPECT_EQ(cov.covariance(0, 0), 0.0);

  PoseCandidate invalid = good;
  invalid.geometrically_valid = false;
  ImageNoiseModel noise;
  EXPECT_EQ(
    est.estimate(invalid, calib, L, noise, cov), CovarianceStatus::InvalidPose);

  EXPECT_EQ(
    est.estimate(good, calib, -1.0, noise, cov),
    CovarianceStatus::InvalidMarkerSize);

  CameraCalibration fisheye = calib;
  fisheye.distortion_model = DistortionModel::Fisheye;
  fisheye.dist_coeffs = {0.1, 0.01, 0.0, 0.0};
  EXPECT_EQ(
    est.estimate(good, fisheye, L, noise, cov),
    CovarianceStatus::InvalidCalibration);

  // Force rank-deficient Jacobian path by using an extremely large relative
  // tolerance so only the dominant singular value counts as nonzero.
  PnpCovarianceEstimator strict(0.999999);
  const auto obs =
    project_obs(8, L, cv::Vec3d(0, 0, 0), cv::Vec3d(0, 0, 2), calib);
  const PoseCandidate cand = localize_preferred(obs, calib, L);
  EXPECT_EQ(
    strict.estimate(cand, calib, L, noise, cov), CovarianceStatus::RankDeficient);
  EXPECT_FALSE(cov.covariance_valid);
  EXPECT_LT(cov.numerical_rank, 6);
}

TEST(VmtPnpCovariance, K_GeometricSensitivitySweep)
{
  // Representative camera (document values).
  const CameraCalibration calib = make_calib(800, 800, 640, 360);
  constexpr double L = 1.0;  // UAV-relevant 1 m marker
  const ImageNoiseModel noise;  // σ_u = 0.5 px
  PnpCovarianceEstimator est;
  SquareMarkerPnp pnp;

  struct Case
  {
    const char * label;
    double z;
    cv::Matx33d R;
    bool distort;
  };

  const CameraCalibration calib_d = make_calib(
    800, 800, 640, 360, {-0.18, 0.04, 0.0, 0.0, 0.0}, DistortionModel::PinholeRadTan);

  const Case cases[] = {
    {"frontal", 5, cv::Matx33d::eye(), false},
    {"frontal", 10, cv::Matx33d::eye(), false},
    {"frontal", 20, cv::Matx33d::eye(), false},
    {"frontal", 30, cv::Matx33d::eye(), false},
    {"frontal", 40, cv::Matx33d::eye(), false},
    {"frontal", 50, cv::Matx33d::eye(), false},
    {"frontal", 80, cv::Matx33d::eye(), false},
    {"oblique_mod", 10, rot_x(20.0 * CV_PI / 180.0), false},
    {"oblique_mod", 30, rot_x(20.0 * CV_PI / 180.0), false},
    {"oblique_mod", 50, rot_x(20.0 * CV_PI / 180.0), false},
    {"oblique_hard", 10, rot_x(40.0 * CV_PI / 180.0) * rot_y(-15.0 * CV_PI / 180.0),
      false},
    {"oblique_hard", 30, rot_x(40.0 * CV_PI / 180.0) * rot_y(-15.0 * CV_PI / 180.0),
      false},
    {"oblique_hard", 50, rot_x(40.0 * CV_PI / 180.0) * rot_y(-15.0 * CV_PI / 180.0),
      false},
    {"frontal_distorted", 20, cv::Matx33d::eye(), true},
    {"oblique_distorted", 30,
      rot_x(25.0 * CV_PI / 180.0) * rot_y(10.0 * CV_PI / 180.0), true},
  };

#ifdef VMT_EVIDENCE_DIR
  std::ofstream csv(evidence_path("geometric_sensitivity.csv"));
  csv << "label,side_m,distance_m,orientation,distorted,"
         "projected_mean_edge_px,n_valid,reprojection_rmse,"
         "s0,s1,s2,s3,s4,s5,numerical_rank,condition,"
         "cov_status,var_rx,var_ry,var_rz,var_tx,var_ty,var_tz,"
         "std_tx,std_ty,std_tz\n";
#endif

  for (const Case & cs : cases) {
    const CameraCalibration & calib_use = cs.distort ? calib_d : calib;
    const cv::Vec3d rvec = rot_to_rvec(cs.R);
    const cv::Vec3d tvec(0.0, 0.0, cs.z);
    const MarkerObservation obs = project_obs(9, L, rvec, tvec, calib_use);

    MarkerPoseResult poses;
    const LocalizeStatus loc = pnp.localize(obs, calib_use, L, poses);
    PnpCovarianceResult cov;

    if (loc != LocalizeStatus::Ok) {
      // Synthetic corners remain projectable, but IPPE validation may reject
      // some long-range / oblique geometries — record as a finding.
#ifdef VMT_EVIDENCE_DIR
      csv << cs.label << "," << L << "," << cs.z << "," << cs.label << ","
          << (cs.distort ? 1 : 0) << ",0,0,nan,0,0,0,0,0,0,0,nan,"
          << static_cast<int>(CovarianceStatus::InvalidPose)
          << ",,,,,,,,localize_status=" << static_cast<int>(loc) << "\n";
#endif
      continue;
    }

    const int idx = best_match_index(poses, rvec, tvec);
    if (idx < 0) {
#ifdef VMT_EVIDENCE_DIR
      csv << cs.label << "," << L << "," << cs.z << "," << cs.label << ","
          << (cs.distort ? 1 : 0) << ",0," << count_valid_candidates(poses)
          << ",nan,0,0,0,0,0,0,0,nan,"
          << static_cast<int>(CovarianceStatus::InvalidPose)
          << ",,,,,,,,no_gt_branch_match\n";
#endif
      continue;
    }

    const PoseCandidate & cand =
      poses.candidates[static_cast<std::size_t>(idx)];
    const CovarianceStatus st =
      est.estimate(cand, calib_use, L, noise, cov);

#ifdef VMT_EVIDENCE_DIR
    csv << cs.label << "," << L << "," << cs.z << "," << cs.label << ","
        << (cs.distort ? 1 : 0) << "," << cand.projected_size_px << ","
        << count_valid_candidates(poses) << "," << cand.reprojection_rmse << ",";
    for (int i = 0; i < 6; ++i) {
      csv << cov.singular_values[static_cast<std::size_t>(i)] << ",";
    }
    csv << cov.numerical_rank << "," << cov.condition_number << ","
        << static_cast<int>(st) << ",";
    if (cov.covariance_valid) {
      csv << cov.covariance(0, 0) << "," << cov.covariance(1, 1) << ","
          << cov.covariance(2, 2) << "," << cov.covariance(3, 3) << ","
          << cov.covariance(4, 4) << "," << cov.covariance(5, 5) << ","
          << std::sqrt(std::max(0.0, cov.covariance(3, 3))) << ","
          << std::sqrt(std::max(0.0, cov.covariance(4, 4))) << ","
          << std::sqrt(std::max(0.0, cov.covariance(5, 5))) << "\n";
    } else {
      csv << ",,,,,,,,\n";
    }
#else
    (void)st;
#endif
    // When localization succeeds, jacobian extraction should succeed even if
    // covariance is later marked rank-deficient.
    EXPECT_TRUE(cov.jacobian_valid) << cs.label << " z=" << cs.z;
  }
}

TEST(VmtPnpCovariance, L_MonteCarloCharacterization)
{
  const CameraCalibration calib = make_calib(600, 600, 320, 240);
  constexpr double L = 0.5;
  constexpr double sigma = 0.5;
  constexpr int N = 200;
  ImageNoiseModel noise;
  noise.sigma_u_px = sigma;
  PnpCovarianceEstimator est;
  SquareMarkerPnp pnp;

  struct Geom
  {
    const char * name;
    cv::Vec3d rvec;
    cv::Vec3d tvec;
  };
  const Geom geoms[] = {
    {"frontal_2m", cv::Vec3d(0, 0, 0), cv::Vec3d(0, 0, 2.0)},
    {"oblique_2m", rot_to_rvec(rot_x(0.3)), cv::Vec3d(0.05, 0, 2.0)},
  };

#ifdef VMT_EVIDENCE_DIR
  std::ofstream csv(evidence_path("monte_carlo_summary.csv"));
  csv << "geometry,n_trials,n_valid_pnp,n_branch_matched,"
         "emp_var_tx,pred_var_tx,emp_var_ty,pred_var_ty,emp_var_tz,pred_var_tz,"
         "emp_var_rx,pred_var_rx,ratio_tz,notes\n";
#endif

  for (const Geom & g : geoms) {
    // Predicted covariance at ground-truth pose (local linearization).
    PoseCandidate gt_cand;
    gt_cand.rvec = g.rvec;
    gt_cand.tvec = g.tvec;
    gt_cand.geometrically_valid = true;
    PnpCovarianceResult pred;
    ASSERT_EQ(est.estimate(gt_cand, calib, L, noise, pred), CovarianceStatus::Ok);

    cv::RNG rng(42u + static_cast<unsigned>(g.name[0]));
    const MarkerObservation clean =
      project_obs(10, L, g.rvec, g.tvec, calib);

    std::vector<cv::Vec6d> errors;
    errors.reserve(N);
    int n_valid = 0;
    int n_matched = 0;

    for (int trial = 0; trial < N; ++trial) {
      MarkerObservation noisy = clean;
      for (int i = 0; i < 4; ++i) {
        noisy.corners[static_cast<std::size_t>(i)].x +=
          static_cast<float>(rng.gaussian(sigma));
        noisy.corners[static_cast<std::size_t>(i)].y +=
          static_cast<float>(rng.gaussian(sigma));
      }
      MarkerPoseResult poses;
      if (pnp.localize(noisy, calib, L, poses) != LocalizeStatus::Ok) {
        continue;
      }
      ++n_valid;
      // Evaluation-only oracle: associate to GT branch by pose proximity.
      const int idx = best_match_index(poses, g.rvec, g.tvec);
      if (idx < 0) {
        continue;
      }
      const PoseCandidate & c =
        poses.candidates[static_cast<std::size_t>(idx)];
      // Skip if associated branch is far (likely wrong planar solution).
      const cv::Vec3d dt = c.tvec - g.tvec;
      if (std::sqrt(dt.dot(dt)) > 0.25) {
        continue;
      }
      ++n_matched;
      cv::Vec6d e;
      e[0] = c.rvec[0] - g.rvec[0];
      e[1] = c.rvec[1] - g.rvec[1];
      e[2] = c.rvec[2] - g.rvec[2];
      e[3] = c.tvec[0] - g.tvec[0];
      e[4] = c.tvec[1] - g.tvec[1];
      e[5] = c.tvec[2] - g.tvec[2];
      errors.push_back(e);
    }

    ASSERT_GT(n_matched, N / 4) << g.name;

    cv::Vec6d mean = cv::Vec6d::all(0);
    for (const auto & e : errors) {
      mean += e;
    }
    mean *= (1.0 / static_cast<double>(errors.size()));

    cv::Matx66d emp = cv::Matx66d::zeros();
    for (const auto & e : errors) {
      const cv::Vec6d d = e - mean;
      for (int r = 0; r < 6; ++r) {
        for (int c = 0; c < 6; ++c) {
          emp(r, c) += d[r] * d[c];
        }
      }
    }
    emp *= (1.0 / static_cast<double>(errors.size() - 1));

    const double ratio_tz = emp(5, 5) / pred.covariance(5, 5);
    // Characterization only — allow broad agreement band for well-conditioned
    // local branch.
    EXPECT_GT(ratio_tz, 0.25) << g.name;
    EXPECT_LT(ratio_tz, 4.0) << g.name;

#ifdef VMT_EVIDENCE_DIR
    csv << g.name << "," << N << "," << n_valid << "," << n_matched << ","
        << emp(3, 3) << "," << pred.covariance(3, 3) << "," << emp(4, 4) << ","
        << pred.covariance(4, 4) << "," << emp(5, 5) << ","
        << pred.covariance(5, 5) << "," << emp(0, 0) << ","
        << pred.covariance(0, 0) << "," << ratio_tz
        << ",oracle_branch_association;native_rvec_delta\n";
#endif
  }
}
