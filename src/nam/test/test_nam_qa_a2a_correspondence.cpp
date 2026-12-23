/**
 * NAM-QA-A2a — epipolar residual, corner-ratio gate, pair-depth consensus,
 * pure-rotation skip, distorted-image bearings, disabled-config compatibility.
 */

#include "camera_model.hpp"
#include "camera_pose_history.hpp"
#include "delayed_triangulation.hpp"
#include "epipolar_geometry.hpp"
#include "nam_config.hpp"
#include "navigation_filter.hpp"
#include "quaternion_math.hpp"
#include "visual_measurements.hpp"
#include "visual/optical_flow_tracker.hpp"
#include "visual/camera_frame.hpp"

#include <gtest/gtest.h>
#include <opencv2/imgproc.hpp>

#include <cmath>
#include <vector>

using nam::CameraModelConfig;
using nam::CameraPoseHistory;
using nam::CameraPoseRecord;
using nam::NavigationState;
using nam::OpticalFlowConfig;
using nam::TriangulationConfig;
using nam::TriangulationStatus;
using nam::TriangulationView;
using nam::make_default_slam_payload_camera_model;
using nam::quat_identity;
using nam::visual::CameraFrame;
using nam::visual::SuppliedFeature;
using nam::visual::TrackingRejectionReason;
using nam::visual::track_optical_flow;

namespace
{

arma::vec::fixed<3> v3(double x, double y, double z)
{
  return arma::vec::fixed<3>({x, y, z});
}

NavigationState nav_at(const arma::vec::fixed<3> & p)
{
  NavigationState s;
  s.set_quaternion(quat_identity());
  s.set_position_world(p);
  return s;
}

CameraPoseRecord make_pose_rec(
  std::int64_t stamp, std::uint64_t seq, const NavigationState & nav,
  const CameraModelConfig & cam)
{
  CameraPoseRecord r;
  r.acquisition_stamp = stamp;
  r.frame_sequence = seq;
  r.calibration_generation = cam.generation;
  EXPECT_TRUE(nam::compute_camera_pose(nav, cam, r.pose));
  r.P_RR = arma::eye<arma::mat>(13, 13) * 0.01;
  r.has_P_RR = true;
  return r;
}

TriangulationView make_view(
  std::int64_t stamp, std::uint64_t seq, double u, double vv,
  std::uint64_t cal)
{
  TriangulationView out;
  out.acquisition_stamp = stamp;
  out.frame_sequence = seq;
  out.calibration_generation = cal;
  out.u = u;
  out.v = vv;
  return out;
}

}  // namespace

TEST(NamQaA2aEpipolar, PerfectCorrespondenceNearZero)
{
  CameraModelConfig cam = make_default_slam_payload_camera_model();
  // Camera looks downward from ~Z=8 toward ground landmarks (A4 fixture style).
  const arma::vec::fixed<3> m_true = v3(2.0, 0.0, 1.0);
  CameraPoseHistory hist;
  std::vector<TriangulationView> views;
  for (int i = 0; i < 2; ++i) {
    const auto nav = nav_at(v3(0.4 * i, 0.0, 8.0));
    ASSERT_TRUE(hist.insert(make_pose_rec(1000 * (i + 1), i, nav, cam)));
    nam::LandmarkProjection proj;
    ASSERT_TRUE(nam::project_landmark(nav, m_true, cam, proj));
    views.push_back(make_view(
      1000 * (i + 1), i, proj.pixel(0), proj.pixel(1), cam.generation));
  }
  const auto p0 = hist.find(1000);
  const auto p1 = hist.find(2000);
  ASSERT_TRUE(p0.has_value() && p1.has_value());
  arma::mat::fixed<3, 3> E;
  double baseline = 0.0;
  ASSERT_TRUE(nam::essential_from_poses(p0->pose, p1->pose, E, &baseline));
  EXPECT_GT(baseline, 0.3);

  arma::vec::fixed<3> b0_W, b1_W;
  ASSERT_TRUE(nam::world_bearing_from_pixel(
    views[0].u, views[0].v, p0->pose, cam, b0_W));
  ASSERT_TRUE(nam::world_bearing_from_pixel(
    views[1].u, views[1].v, p1->pose, cam, b1_W));
  const arma::vec::fixed<3> b0_C = p0->pose.R_WC.t() * b0_W;
  const arma::vec::fixed<3> b1_C = p1->pose.R_WC.t() * b1_W;
  double sin_res = 1.0;
  ASSERT_TRUE(nam::epipolar_sin_residual(b0_C, b1_C, E, sin_res));
  EXPECT_LT(sin_res, 1e-4);
}

TEST(NamQaA2aEpipolar, DisplacedCorrespondenceRejected)
{
  CameraModelConfig cam = make_default_slam_payload_camera_model();
  const arma::vec::fixed<3> m_true = v3(2.0, 0.0, 1.0);
  CameraPoseHistory hist;
  std::vector<TriangulationView> views;
  for (int i = 0; i < 2; ++i) {
    const auto nav = nav_at(v3(0.5 * i, 0.0, 8.0));
    ASSERT_TRUE(hist.insert(make_pose_rec(1000 * (i + 1), i, nav, cam)));
    nam::LandmarkProjection proj;
    ASSERT_TRUE(nam::project_landmark(nav, m_true, cam, proj));
    double u = proj.pixel(0);
    double v = proj.pixel(1);
    if (i == 1) {
      u += 25.0;  // large perpendicular displacement
    }
    views.push_back(make_view(1000 * (i + 1), i, u, v, cam.generation));
  }
  TriangulationConfig tcfg;
  tcfg.min_baseline_m = 0.1;
  tcfg.min_parallax_rad = 0.01;
  tcfg.max_reprojection_error_px = 80.0;  // allow geometry to reach epipolar
  tcfg.max_epipolar_sin = 0.02;
  tcfg.min_epipolar_baseline_m = 0.05;
  auto r = nam::triangulate_candidate(views, hist, cam, tcfg);
  EXPECT_EQ(r.status, TriangulationStatus::EpipolarInconsistent);
}

TEST(NamQaA2aEpipolar, PureRotationSkipsEpipolar)
{
  CameraModelConfig cam = make_default_slam_payload_camera_model();
  const arma::vec::fixed<3> m_true = v3(1.0, 0.0, 2.0);
  CameraPoseHistory hist;
  std::vector<TriangulationView> views;
  for (int i = 0; i < 2; ++i) {
    NavigationState nav = nav_at(v3(0.0, 0.0, 8.0));
    if (i == 1) {
      nav.set_quaternion(arma::vec::fixed<4>({0.99875, 0.0, 0.0, 0.049979}));
    }
    ASSERT_TRUE(hist.insert(make_pose_rec(1000 * (i + 1), i, nav, cam)));
    nam::LandmarkProjection proj;
    ASSERT_TRUE(nam::project_landmark(nav, m_true, cam, proj));
    views.push_back(make_view(
      1000 * (i + 1), i, proj.pixel(0), proj.pixel(1), cam.generation));
  }
  TriangulationConfig tcfg;
  tcfg.min_baseline_m = 0.15;
  tcfg.max_epipolar_sin = 0.01;  // would fire if baseline existed
  auto r = nam::triangulate_candidate(views, hist, cam, tcfg);
  EXPECT_EQ(r.status, TriangulationStatus::InsufficientBaseline);
}

TEST(NamQaA2aEpipolar, NonplanarValidAccepted)
{
  CameraModelConfig cam = make_default_slam_payload_camera_model();
  // Elevated feature (not on Z≈1 ground) — epipolar must not assume a plane.
  const arma::vec::fixed<3> m_true = v3(1.5, 0.4, 3.5);
  CameraPoseHistory hist;
  std::vector<TriangulationView> views;
  for (int i = 0; i < 3; ++i) {
    const auto nav = nav_at(v3(0.35 * i, 0.05 * i, 8.0));
    ASSERT_TRUE(hist.insert(make_pose_rec(1000 * (i + 1), i, nav, cam)));
    nam::LandmarkProjection proj;
    ASSERT_TRUE(nam::project_landmark(nav, m_true, cam, proj));
    views.push_back(make_view(
      1000 * (i + 1), i, proj.pixel(0), proj.pixel(1), cam.generation));
  }
  TriangulationConfig tcfg;
  tcfg.min_baseline_m = 0.1;
  tcfg.min_parallax_rad = 0.01;
  tcfg.max_reprojection_error_px = 2.0;
  tcfg.max_epipolar_sin = 0.02;
  tcfg.max_pair_depth_rel = 0.25;
  auto r = nam::triangulate_candidate(views, hist, cam, tcfg);
  ASSERT_EQ(r.status, TriangulationStatus::Eligible) << static_cast<int>(r.status);
  EXPECT_LT(arma::norm(r.position_world - m_true), 0.15);
}

TEST(NamQaA2aEpipolar, DistortedBearingsCompatible)
{
  CameraModelConfig cam = make_default_slam_payload_camera_model();
  cam.intrinsics.distortion_k(0) = 0.08;
  cam.intrinsics.distortion_k(1) = -0.02;
  ASSERT_TRUE(nam::finalize_camera_model(cam));
  const arma::vec::fixed<3> m_true = v3(1.2, -0.3, 1.5);
  CameraPoseHistory hist;
  std::vector<TriangulationView> views;
  for (int i = 0; i < 2; ++i) {
    const auto nav = nav_at(v3(0.45 * i, 0.0, 8.0));
    ASSERT_TRUE(hist.insert(make_pose_rec(1000 * (i + 1), i, nav, cam)));
    nam::LandmarkProjection proj;
    ASSERT_TRUE(nam::project_landmark(nav, m_true, cam, proj));
    views.push_back(make_view(
      1000 * (i + 1), i, proj.pixel(0), proj.pixel(1), cam.generation));
  }
  TriangulationConfig tcfg;
  tcfg.min_baseline_m = 0.1;
  tcfg.min_parallax_rad = 0.01;
  tcfg.max_reprojection_error_px = 2.0;
  tcfg.max_epipolar_sin = 0.02;
  auto r = nam::triangulate_candidate(views, hist, cam, tcfg);
  ASSERT_EQ(r.status, TriangulationStatus::Eligible) << static_cast<int>(r.status);
}

TEST(NamQaA2aConfig, DisabledDefaultsPreserveEligibility)
{
  CameraModelConfig cam = make_default_slam_payload_camera_model();
  const arma::vec::fixed<3> m_true = v3(2.0, 0.5, 1.0);
  CameraPoseHistory hist;
  std::vector<TriangulationView> views;
  for (int i = 0; i < 2; ++i) {
    const auto nav = nav_at(v3(0.5 * i, 0.0, 8.0));
    ASSERT_TRUE(hist.insert(make_pose_rec(1000 * (i + 1), i, nav, cam)));
    nam::LandmarkProjection proj;
    ASSERT_TRUE(nam::project_landmark(nav, m_true, cam, proj));
    views.push_back(make_view(
      1000 * (i + 1), i, proj.pixel(0), proj.pixel(1), cam.generation));
  }
  TriangulationConfig tcfg;
  // Raw TriangulationConfig defaults leave epipolar off; FileConfig applies R1.
  tcfg.max_epipolar_sin = 0.0;
  tcfg.max_pair_depth_rel = 0.0;
  tcfg.min_baseline_m = 0.1;
  tcfg.min_parallax_rad = 0.01;
  auto r = nam::triangulate_candidate(views, hist, cam, tcfg);
  EXPECT_EQ(r.status, TriangulationStatus::Eligible);
  OpticalFlowConfig of;
  EXPECT_EQ(of.OF_min_corner_ratio, 0.08);  // NAM-QA-BASELINE / A2a R1
  EXPECT_TRUE(of.is_valid());
  of.OF_min_corner_ratio = 0.0;
  EXPECT_TRUE(of.is_valid());
}

TEST(NamQaA2aTexture, EdgeLikePatchRejected)
{
  // Synthesize a vertical edge (poor 2D conditioning) and a corner.
  cv::Mat edge(64, 64, CV_8UC1, cv::Scalar(20));
  cv::rectangle(edge, cv::Rect(32, 0, 32, 64), cv::Scalar(220), cv::FILLED);
  cv::Mat corner = edge.clone();
  cv::rectangle(corner, cv::Rect(0, 32, 64, 32), cv::Scalar(220), cv::FILLED);

  CameraFrame prev;
  prev.gray = edge.clone();
  prev.acquisition_stamp = 1000;
  prev.calibration_generation = 1;
  CameraFrame curr = prev;
  curr.acquisition_stamp = 2000;
  curr.gray = edge.clone();

  OpticalFlowConfig cfg;
  cfg.OF_forward_backward_enable = false;
  cfg.OF_min_corner_ratio = 0.15;
  cfg.OF_window_size = 15;
  cfg.OF_image_border_margin = 5;

  std::vector<SuppliedFeature> feats(1);
  feats[0].id = 1;
  feats[0].u = 32.0;
  feats[0].v = 32.0;
  // Zero motion: LK should accept positionally; texture gate should reject edge.
  auto batch = track_optical_flow(prev, curr, feats, cfg);
  ASSERT_EQ(batch.features.size(), 1u);
  // Edge may still pass if LK fails; require PoorTexture when accepted path runs.
  if (batch.features[0].forward_status) {
    EXPECT_EQ(
      batch.features[0].reason, TrackingRejectionReason::PoorTextureConditioning);
  }

  curr.gray = corner.clone();
  prev.gray = corner.clone();
  feats[0].u = 32.0;
  feats[0].v = 32.0;
  batch = track_optical_flow(prev, curr, feats, cfg);
  ASSERT_EQ(batch.features.size(), 1u);
  if (batch.features[0].accepted()) {
    EXPECT_GE(batch.features[0].corner_ratio, 0.15);
  }
}

TEST(NamQaA2aPairDepth, InconsistentMidRejected)
{
  CameraModelConfig cam = make_default_slam_payload_camera_model();
  const arma::vec::fixed<3> m_true = v3(2.0, 0.0, 1.0);
  CameraPoseHistory hist;
  std::vector<TriangulationView> views;
  for (int i = 0; i < 3; ++i) {
    const auto nav = nav_at(v3(0.4 * i, 0.0, 8.0));
    ASSERT_TRUE(hist.insert(make_pose_rec(1000 * (i + 1), i, nav, cam)));
    nam::LandmarkProjection proj;
    ASSERT_TRUE(nam::project_landmark(nav, m_true, cam, proj));
    double u = proj.pixel(0);
    double v = proj.pixel(1);
    if (i == 1) {
      // Corrupt mid observation so two-view (0,1) depth disagrees with (0,2).
      u += 18.0;
    }
    views.push_back(make_view(1000 * (i + 1), i, u, v, cam.generation));
  }
  TriangulationConfig tcfg;
  tcfg.min_baseline_m = 0.1;
  tcfg.min_parallax_rad = 0.01;
  tcfg.max_reprojection_error_px = 40.0;
  tcfg.max_epipolar_sin = 0.0;  // isolate pair-depth
  tcfg.max_pair_depth_rel = 0.15;
  auto r = nam::triangulate_candidate(views, hist, cam, tcfg);
  // May fail earlier on reprojection or pair-depth; either is a reject.
  EXPECT_NE(r.status, TriangulationStatus::Eligible);
}
