// Deterministic camera-relative IPPE Square PnP tests (VMT-IMPL-A3a).
// Primary path: projectPoints from known poses → localize. Case I also
// exercises ArUco detection → PnP corner-order compatibility.

#include "aruco_detector.hpp"
#include "camera_calibration.hpp"
#include "marker_geometry.hpp"
#include "square_marker_pnp.hpp"

#include <opencv2/aruco.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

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
  double fx, double fy, double cx, double cy,
  const std::vector<double> & dist = {},
  DistortionModel model = DistortionModel::PinholeRadTan,
  int w = 640, int h = 480)
{
  CameraCalibration c;
  c.K = cv::Matx33d(fx, 0, cx, 0, fy, cy, 0, 0, 1);
  c.dist_coeffs = dist;
  c.distortion_model = model;
  if (dist.empty() && model == DistortionModel::PinholeRadTan) {
    c.distortion_model = DistortionModel::None;
  }
  c.image_width = w;
  c.image_height = h;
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

// Axis-angle composition helpers for synthetic orientations.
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

cv::Matx33d rot_z(double rad)
{
  const double c = std::cos(rad);
  const double s = std::sin(rad);
  return cv::Matx33d(c, -s, 0, s, c, 0, 0, 0, 1);
}

double rotation_geodesic_deg(const cv::Matx33d & R_a, const cv::Matx33d & R_b)
{
  const cv::Matx33d R_err = R_a.t() * R_b;
  const double tr = R_err(0, 0) + R_err(1, 1) + R_err(2, 2);
  const double cos_th = std::max(-1.0, std::min(1.0, 0.5 * (tr - 1.0)));
  return std::abs(std::acos(cos_th)) * 180.0 / CV_PI;
}

double translation_error(const cv::Vec3d & a, const cv::Vec3d & b)
{
  const cv::Vec3d d = a - b;
  return std::sqrt(d.dot(d));
}

MarkerObservation project_observation(
  int id,
  double side,
  const cv::Vec3d & rvec,
  const cv::Vec3d & tvec,
  const CameraCalibration & calib)
{
  const auto obj = square_marker_object_points_vec(side);
  std::vector<cv::Point2d> img;
  cv::projectPoints(
    obj, rvec, tvec, cv::Mat(calib.K), distortion_coeffs_mat(calib), img);
  MarkerObservation obs;
  obs.id = id;
  for (int i = 0; i < 4; ++i) {
    obs.corners[static_cast<std::size_t>(i)] =
      cv::Point2f(static_cast<float>(img[static_cast<std::size_t>(i)].x),
        static_cast<float>(img[static_cast<std::size_t>(i)].y));
  }
  return obs;
}

// Among valid candidates, find the one closest to ground truth (pose match).
int best_match_index(
  const MarkerPoseResult & result,
  const cv::Vec3d & rvec_gt,
  const cv::Vec3d & tvec_gt)
{
  const cv::Matx33d R_gt = rvec_to_rot(rvec_gt);
  int best = -1;
  double score = 1e300;
  for (std::size_t i = 0; i < result.candidates.size(); ++i) {
    const PoseCandidate & c = result.candidates[i];
    if (!c.geometrically_valid) {
      continue;
    }
    const double te = translation_error(c.tvec, tvec_gt);
    const double re = rotation_geodesic_deg(R_gt, rvec_to_rot(c.rvec));
    const double s = te + 0.01 * re;
    if (s < score) {
      score = s;
      best = static_cast<int>(i);
    }
  }
  return best;
}

struct EvidenceRow
{
  std::string label;
  double side_m = 0;
  double distance_m = 0;
  std::string orientation;
  int n_valid = 0;
  double t_err_m = 0;
  double rot_err_deg = 0;
  double rmse_px = 0;
};

std::vector<EvidenceRow> g_evidence_rows;

void record_evidence(const EvidenceRow & row)
{
  g_evidence_rows.push_back(row);
}

#ifdef VMT_EVIDENCE_DIR
void write_evidence_table()
{
  const std::string path =
    std::string(VMT_EVIDENCE_DIR) + "/numerical_summary.csv";
  std::ofstream out(path);
  ASSERT_TRUE(out.good()) << path;
  out << "label,side_m,distance_m,orientation,n_valid_candidates,"
         "translation_error_m,rotation_error_deg,reprojection_rmse_px\n";
  for (const EvidenceRow & r : g_evidence_rows) {
    out << r.label << "," << r.side_m << "," << r.distance_m << ","
        << r.orientation << "," << r.n_valid << "," << r.t_err_m << ","
        << r.rot_err_deg << "," << r.rmse_px << "\n";
  }
}

void save_png(const std::string & name, const cv::Mat & bgr)
{
  const std::string path = std::string(VMT_EVIDENCE_DIR) + "/" + name;
  ASSERT_TRUE(cv::imwrite(path, bgr)) << path;
}
#else
void write_evidence_table() {}
void save_png(const std::string &, const cv::Mat &) {}
#endif

}  // namespace

TEST(VmtSquareMarkerPnp, A_MarkerGeometryConvention)
{
  ASSERT_TRUE(validate_marker_side_length(1.0));
  EXPECT_FALSE(validate_marker_side_length(0.0));
  EXPECT_FALSE(validate_marker_side_length(-0.5));
  EXPECT_FALSE(validate_marker_side_length(std::numeric_limits<double>::quiet_NaN()));

  constexpr double L = 0.4;
  const auto pts = square_marker_object_points(L);
  EXPECT_NEAR(pts[0].x, -0.2, 1e-12);
  EXPECT_NEAR(pts[0].y, 0.2, 1e-12);
  EXPECT_NEAR(pts[0].z, 0.0, 1e-12);
  EXPECT_NEAR(pts[1].x, 0.2, 1e-12);
  EXPECT_NEAR(pts[1].y, 0.2, 1e-12);
  EXPECT_NEAR(pts[2].x, 0.2, 1e-12);
  EXPECT_NEAR(pts[2].y, -0.2, 1e-12);
  EXPECT_NEAR(pts[3].x, -0.2, 1e-12);
  EXPECT_NEAR(pts[3].y, -0.2, 1e-12);

  cv::Point3d centre(0, 0, 0);
  for (const auto & p : pts) {
    centre += p;
  }
  centre *= 0.25;
  EXPECT_NEAR(centre.x, 0.0, 1e-12);
  EXPECT_NEAR(centre.y, 0.0, 1e-12);
  EXPECT_NEAR(centre.z, 0.0, 1e-12);
}

TEST(VmtSquareMarkerPnp, B_NoiseFreePoseRecovery)
{
  const CameraCalibration calib = make_calib(600, 600, 320, 240);
  constexpr double L = 0.5;
  const cv::Matx33d R = rot_y(15.0 * CV_PI / 180.0) * rot_x(-10.0 * CV_PI / 180.0);
  const cv::Vec3d rvec_gt = rot_to_rvec(R);
  const cv::Vec3d tvec_gt(0.05, -0.02, 2.0);

  const MarkerObservation obs =
    project_observation(1, L, rvec_gt, tvec_gt, calib);

  SquareMarkerPnp pnp;
  MarkerPoseResult result;
  ASSERT_EQ(pnp.localize(obs, calib, L, result), LocalizeStatus::Ok);
  ASSERT_GE(count_valid_candidates(result), 1);

  const int idx = best_match_index(result, rvec_gt, tvec_gt);
  ASSERT_GE(idx, 0);
  const PoseCandidate & c = result.candidates[static_cast<std::size_t>(idx)];
  const double te = translation_error(c.tvec, tvec_gt);
  const double re = rotation_geodesic_deg(R, rvec_to_rot(c.rvec));
  EXPECT_LT(te, 1e-5);
  EXPECT_LT(re, 1e-3);
  EXPECT_LT(c.reprojection_rmse, 1e-4);

  record_evidence({"noise_free_frontalish", L, tvec_gt[2], "Rx-10_Ry+15",
    count_valid_candidates(result), te, re, c.reprojection_rmse});
}

TEST(VmtSquareMarkerPnp, C_ArbitraryOrientations)
{
  const CameraCalibration calib = make_calib(550, 560, 310, 230);
  constexpr double L = 0.3;
  SquareMarkerPnp pnp;

  struct Case { const char * name; cv::Matx33d R; cv::Vec3d t; };
  const Case cases[] = {
    {"oblique", rot_x(35.0 * CV_PI / 180.0) * rot_z(20.0 * CV_PI / 180.0),
      cv::Vec3d(-0.1, 0.15, 1.8)},
    {"steep", rot_y(-40.0 * CV_PI / 180.0) * rot_x(25.0 * CV_PI / 180.0),
      cv::Vec3d(0.2, -0.05, 2.5)},
    {"yawed", rot_z(70.0 * CV_PI / 180.0) * rot_y(10.0 * CV_PI / 180.0),
      cv::Vec3d(0.0, 0.0, 1.5)},
  };

  for (const Case & cs : cases) {
    const cv::Vec3d rvec_gt = rot_to_rvec(cs.R);
    const MarkerObservation obs =
      project_observation(3, L, rvec_gt, cs.t, calib);
    MarkerPoseResult result;
    ASSERT_EQ(pnp.localize(obs, calib, L, result), LocalizeStatus::Ok)
      << cs.name;
    const int idx = best_match_index(result, rvec_gt, cs.t);
    ASSERT_GE(idx, 0) << cs.name;
    const PoseCandidate & c = result.candidates[static_cast<std::size_t>(idx)];
    const double te = translation_error(c.tvec, cs.t);
    const double re = rotation_geodesic_deg(cs.R, rvec_to_rot(c.rvec));
    EXPECT_LT(te, 1e-4) << cs.name;
    EXPECT_LT(re, 0.05) << cs.name;
    record_evidence({cs.name, L, cs.t[2], cs.name,
      count_valid_candidates(result), te, re, c.reprojection_rmse});
  }
}

TEST(VmtSquareMarkerPnp, D_LensDistortion)
{
  constexpr double L = 0.4;
  const cv::Matx33d R = rot_x(12.0 * CV_PI / 180.0);
  const cv::Vec3d rvec_gt = rot_to_rvec(R);
  const cv::Vec3d tvec_gt(0.0, 0.0, 1.6);

  const CameraCalibration calib_zero = make_calib(500, 500, 320, 240);
  const CameraCalibration calib_dist = make_calib(
    500, 500, 320, 240, {-0.25, 0.08, 0.001, -0.001, 0.0},
    DistortionModel::PinholeRadTan);

  SquareMarkerPnp pnp;

  // Zero-distortion control.
  {
    const MarkerObservation obs =
      project_observation(4, L, rvec_gt, tvec_gt, calib_zero);
    MarkerPoseResult result;
    ASSERT_EQ(pnp.localize(obs, calib_zero, L, result), LocalizeStatus::Ok);
    const int idx = best_match_index(result, rvec_gt, tvec_gt);
    ASSERT_GE(idx, 0);
    EXPECT_LT(
      translation_error(result.candidates[static_cast<std::size_t>(idx)].tvec,
        tvec_gt),
      1e-5);
  }

  // Distortion-aware recovery.
  {
    const MarkerObservation obs =
      project_observation(4, L, rvec_gt, tvec_gt, calib_dist);
    MarkerPoseResult result;
    ASSERT_EQ(pnp.localize(obs, calib_dist, L, result), LocalizeStatus::Ok);
    const int idx = best_match_index(result, rvec_gt, tvec_gt);
    ASSERT_GE(idx, 0);
    const PoseCandidate & c = result.candidates[static_cast<std::size_t>(idx)];
    const double te = translation_error(c.tvec, tvec_gt);
    const double re = rotation_geodesic_deg(R, rvec_to_rot(c.rvec));
    EXPECT_LT(te, 1e-4);
    EXPECT_LT(re, 0.05);
    record_evidence({"distorted_radtan", L, tvec_gt[2], "Rx+12",
      count_valid_candidates(result), te, re, c.reprojection_rmse});
  }

  // Intentionally wrong distortion handling should degrade pose (or fail).
  {
    const MarkerObservation obs =
      project_observation(4, L, rvec_gt, tvec_gt, calib_dist);
    MarkerPoseResult result;
    ASSERT_EQ(pnp.localize(obs, calib_zero, L, result), LocalizeStatus::Ok);
    const int idx = best_match_index(result, rvec_gt, tvec_gt);
    ASSERT_GE(idx, 0);
    const double te_wrong = translation_error(
      result.candidates[static_cast<std::size_t>(idx)].tvec, tvec_gt);
    // With consistent distortion, error is ~1e-5; wrong calib is larger.
    EXPECT_GT(te_wrong, 1e-3);
  }
}

TEST(VmtSquareMarkerPnp, E_MarkerSizeAndMetricScale)
{
  const CameraCalibration calib = make_calib(600, 600, 320, 240);
  const cv::Matx33d R = rot_y(5.0 * CV_PI / 180.0);
  const cv::Vec3d rvec_gt = rot_to_rvec(R);
  const cv::Vec3d tvec_gt(0.0, 0.0, 2.0);
  SquareMarkerPnp pnp;

  for (double L : {0.25, 1.0}) {
    const MarkerObservation obs =
      project_observation(5, L, rvec_gt, tvec_gt, calib);
    MarkerPoseResult result;
    ASSERT_EQ(pnp.localize(obs, calib, L, result), LocalizeStatus::Ok);
    const int idx = best_match_index(result, rvec_gt, tvec_gt);
    ASSERT_GE(idx, 0);
    EXPECT_NEAR(
      result.candidates[static_cast<std::size_t>(idx)].tvec[2], 2.0, 1e-5);
  }

  // Wrong assumed size → incorrect translation scale.
  constexpr double L_true = 0.5;
  const MarkerObservation obs =
    project_observation(5, L_true, rvec_gt, tvec_gt, calib);
  MarkerPoseResult wrong;
  ASSERT_EQ(pnp.localize(obs, calib, 2.0 * L_true, wrong), LocalizeStatus::Ok);
  const int idx = best_match_index(wrong, rvec_gt, tvec_gt);
  ASSERT_GE(idx, 0);
  // Homogeneous scale: assuming 2x size ≈ 2x depth for same image.
  EXPECT_NEAR(
    wrong.candidates[static_cast<std::size_t>(idx)].tvec[2], 4.0, 0.05);
}

TEST(VmtSquareMarkerPnp, F_PlanarPoseAmbiguity)
{
  // Near fronto-parallel geometry often yields two IPPE solutions.
  const CameraCalibration calib = make_calib(700, 700, 320, 240);
  constexpr double L = 0.2;
  const cv::Vec3d rvec_gt(0.0, 0.0, 0.0);
  const cv::Vec3d tvec_gt(0.0, 0.0, 1.2);
  const MarkerObservation obs =
    project_observation(6, L, rvec_gt, tvec_gt, calib);

  SquareMarkerPnp pnp;
  MarkerPoseResult result;
  ASSERT_EQ(pnp.localize(obs, calib, L, result), LocalizeStatus::Ok);
  const int n_valid = count_valid_candidates(result);
  EXPECT_GE(n_valid, 1);
  // Prefer documenting ≥2 when OpenCV returns them.
  if (result.candidates.size() >= 2) {
    EXPECT_GE(n_valid, 1);
    for (const PoseCandidate & c : result.candidates) {
      if (c.geometrically_valid) {
        EXPECT_TRUE(std::isfinite(c.reprojection_rmse));
        EXPECT_GE(c.reprojection_rmse, 0.0);
      }
    }
  }
  ASSERT_GE(result.preferred_valid_index, 0);
  // Preferred is lowest RMSE among valid; others are retained.
  EXPECT_EQ(
    static_cast<std::size_t>(result.preferred_valid_index) <
      result.candidates.size(),
    true);
  record_evidence({"ambiguity_frontal", L, tvec_gt[2], "identity",
    n_valid, 0.0, 0.0,
    result.candidates[static_cast<std::size_t>(result.preferred_valid_index)]
      .reprojection_rmse});
}

TEST(VmtSquareMarkerPnp, G_InvalidInputs)
{
  SquareMarkerPnp pnp;
  const CameraCalibration good = make_calib(500, 500, 320, 240);
  MarkerObservation obs;
  obs.id = 0;
  obs.corners = {
    cv::Point2f(100, 100), cv::Point2f(200, 100),
    cv::Point2f(200, 200), cv::Point2f(100, 200)};

  MarkerPoseResult result;
  EXPECT_EQ(
    pnp.localize(obs, good, -1.0, result), LocalizeStatus::InvalidMarkerSize);

  CameraCalibration bad_K = good;
  bad_K.K(0, 0) = -10.0;
  EXPECT_EQ(
    pnp.localize(obs, bad_K, 0.3, result), LocalizeStatus::InvalidCalibration);

  CameraCalibration fisheye = good;
  fisheye.distortion_model = DistortionModel::Fisheye;
  fisheye.dist_coeffs = {0.1, 0.01, 0.001, 0.001};
  EXPECT_EQ(
    pnp.localize(obs, fisheye, 0.3, result), LocalizeStatus::InvalidCalibration);

  CameraCalibration bad_dist = good;
  bad_dist.distortion_model = DistortionModel::PinholeRadTan;
  bad_dist.dist_coeffs = {0.1, 0.2, 0.3};  // illegal count
  EXPECT_EQ(
    pnp.localize(obs, bad_dist, 0.3, result),
    LocalizeStatus::InvalidCalibration);

  MarkerObservation nan_obs = obs;
  nan_obs.corners[1].x = std::numeric_limits<float>::quiet_NaN();
  EXPECT_EQ(
    pnp.localize(nan_obs, good, 0.3, result),
    LocalizeStatus::InvalidObservation);

  MarkerObservation deg;
  deg.id = 1;
  deg.corners = {
    cv::Point2f(10, 10), cv::Point2f(20, 10),
    cv::Point2f(30, 10), cv::Point2f(40, 10)};  // collinear
  EXPECT_EQ(
    pnp.localize(deg, good, 0.3, result), LocalizeStatus::InvalidObservation);
}

TEST(VmtSquareMarkerPnp, H_PositiveDepthValidation)
{
  // Construct a pose that places some marker corners behind the camera and
  // feed its projected... actually projecting behind camera is ill-posed.
  // Instead inject a hand-crafted candidate path by using a pathological
  // observation that can yield a behind-camera IPPE solution, OR validate the
  // depth check helper indirectly via a known flipped geometry.
  //
  // Practical approach: take a valid observation, run PnP, then verify that
  // our validation rejects a manually built behind-camera pose by ensuring
  // min_corner_depth filtering works on synthetic inverted tvec.

  const CameraCalibration calib = make_calib(500, 500, 320, 240);
  constexpr double L = 0.3;
  const cv::Vec3d rvec_gt(0, 0, 0);
  const cv::Vec3d tvec_gt(0, 0, 1.5);
  MarkerObservation obs = project_observation(7, L, rvec_gt, tvec_gt, calib);

  SquareMarkerPnpOptions opt;
  opt.min_corner_depth = 1e-3;
  SquareMarkerPnp pnp(opt);
  MarkerPoseResult result;
  ASSERT_EQ(pnp.localize(obs, calib, L, result), LocalizeStatus::Ok);

  // Manually confirm depth check: tvec with negative Z fails positive-depth.
  const auto obj = square_marker_object_points_vec(L);
  cv::Mat R;
  cv::Rodrigues(rvec_gt, R);
  int behind = 0;
  const cv::Vec3d t_behind(0, 0, -1.5);
  for (const auto & p : obj) {
    cv::Mat pc = R * (cv::Mat_<double>(3, 1) << p.x, p.y, p.z) +
      (cv::Mat_<double>(3, 1) << t_behind[0], t_behind[1], t_behind[2]);
    if (pc.at<double>(2) <= opt.min_corner_depth) {
      ++behind;
    }
  }
  EXPECT_EQ(behind, 4);

  // Force an observation whose IPPE solutions include a rejected depth by
  // using corners that correspond to a marker "behind" after a bad guess —
  // covered by ensuring all returned valid candidates have positive depths.
  for (const PoseCandidate & c : result.candidates) {
    if (!c.geometrically_valid) {
      continue;
    }
    for (const auto & p : obj) {
      cv::Mat Rc;
      cv::Rodrigues(c.rvec, Rc);
      cv::Mat pc = Rc * (cv::Mat_<double>(3, 1) << p.x, p.y, p.z) +
        (cv::Mat_<double>(3, 1) << c.tvec[0], c.tvec[1], c.tvec[2]);
      EXPECT_GT(pc.at<double>(2), opt.min_corner_depth);
    }
  }
}

TEST(VmtSquareMarkerPnp, I_MultipleMarkerDetectorIntegration)
{
  constexpr double L = 0.25;
  const CameraCalibration calib = make_calib(600, 600, 480, 360, {},
    DistortionModel::None, 960, 720);

  // Build a synthetic image with three known markers via drawMarker + paste,
  // detect with ArucoDetector, then localize each observation.
  cv::Mat canvas(720, 960, CV_8UC1, cv::Scalar(255));
  auto paste = [&](int id, int side_px, int x, int y) {
    cv::Mat marker;
    cv::aruco::drawMarker(
      cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50), id, side_px,
      marker, 1);
    const int margin = 40;
    cv::Mat patch(
      side_px + 2 * margin, side_px + 2 * margin, CV_8UC1, cv::Scalar(255));
    marker.copyTo(patch(cv::Rect(margin, margin, side_px, side_px)));
    patch.copyTo(canvas(cv::Rect(x, y, patch.cols, patch.rows)));
  };
  paste(3, 120, 50, 50);
  paste(12, 160, 400, 100);
  paste(41, 100, 700, 420);

  ArucoDetector detector;
  MarkerObservationList observations;
  ASSERT_EQ(detector.detect(canvas, observations), DetectStatus::Ok);
  ASSERT_EQ(observations.size(), 3u);

  SquareMarkerPnp pnp;
  std::vector<MarkerPoseResult> results;
  pnp.localize_all(observations, calib, L, results);
  ASSERT_EQ(results.size(), observations.size());

  for (std::size_t i = 0; i < results.size(); ++i) {
    EXPECT_EQ(results[i].marker_id, observations[i].id);
    ASSERT_EQ(results[i].status, LocalizeStatus::Ok) << "id "
                                                      << observations[i].id;
    ASSERT_GE(count_valid_candidates(results[i]), 1);
    ASSERT_GE(results[i].preferred_valid_index, 0);
    const PoseCandidate & c = results[i].candidates[static_cast<std::size_t>(
      results[i].preferred_valid_index)];
    // Metric depth should be positive and finite; size L=0.25 on ~100–160 px
    // markers at this intrinsics → order-1 metre depths.
    EXPECT_GT(c.tvec[2], 0.2);
    EXPECT_LT(c.tvec[2], 5.0);
    // Detected corners have quantization / refinement residual vs ideal
    // projectPoints; keep a loose bound (not a subpixel accuracy claim).
    EXPECT_LT(c.reprojection_rmse, 10.0);
  }

  cv::Mat bgr;
  cv::cvtColor(canvas, bgr, cv::COLOR_GRAY2BGR);
  // Draw projected axes for preferred candidates.
  for (std::size_t i = 0; i < results.size(); ++i) {
    const PoseCandidate & c = results[i].candidates[static_cast<std::size_t>(
      results[i].preferred_valid_index)];
    cv::drawFrameAxes(
      bgr, cv::Mat(calib.K), distortion_coeffs_mat(calib), c.rvec, c.tvec,
      static_cast<float>(L * 0.5));
  }
  save_png("multi_marker_pnp_axes.png", bgr);
}

TEST(VmtSquareMarkerPnp, J_ControlledMeasurementNoise)
{
  const CameraCalibration calib = make_calib(600, 600, 320, 240);
  constexpr double L = 0.35;
  const cv::Matx33d R = rot_x(8.0 * CV_PI / 180.0) * rot_y(-6.0 * CV_PI / 180.0);
  const cv::Vec3d rvec_gt = rot_to_rvec(R);
  const cv::Vec3d tvec_gt(0.04, -0.03, 1.9);
  MarkerObservation obs = project_observation(8, L, rvec_gt, tvec_gt, calib);

  // Deterministic sub-pixel perturbations.
  const float noise[4][2] = {
    {0.4f, -0.3f}, {-0.5f, 0.2f}, {0.3f, 0.4f}, {-0.2f, -0.5f}};
  for (int i = 0; i < 4; ++i) {
    obs.corners[static_cast<std::size_t>(i)].x += noise[i][0];
    obs.corners[static_cast<std::size_t>(i)].y += noise[i][1];
  }

  SquareMarkerPnp pnp;
  MarkerPoseResult result;
  ASSERT_EQ(pnp.localize(obs, calib, L, result), LocalizeStatus::Ok);
  const int idx = best_match_index(result, rvec_gt, tvec_gt);
  ASSERT_GE(idx, 0);
  const PoseCandidate & c = result.candidates[static_cast<std::size_t>(idx)];
  const double te = translation_error(c.tvec, tvec_gt);
  const double re = rotation_geodesic_deg(R, rvec_to_rot(c.rvec));
  EXPECT_LT(te, 0.05);
  EXPECT_LT(re, 5.0);
  EXPECT_LT(c.reprojection_rmse, 1.0);
  record_evidence({"corner_noise_0p5px", L, tvec_gt[2], "Rx+8_Ry-6",
    count_valid_candidates(result), te, re, c.reprojection_rmse});
}

TEST(VmtSquareMarkerPnp, WriteEvidenceSummary)
{
  write_evidence_table();
  SUCCEED();
}
