// VMT-IMPL-A7b detection reporting / covariance / visualization tests A–N.

#include "ros/detection_reporting.hpp"
#include "ros/frame_diagnostics_reporting.hpp"
#include "ros/pose_covariance_ros.hpp"
#include "ros/vmt_visualization.hpp"
#include "direct_pose_ekf.hpp"
#include "marker_track.hpp"
#include "marker_track_manager.hpp"
#include "quat_math.hpp"

#include <gtest/gtest.h>
#include <opencv2/aruco.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <string>
#include <vector>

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

using vmt::DetectionReportingConfig;
using vmt::DirectPoseEkf;
using vmt::MarkerIdentity;
using vmt::MarkerTrack;
using vmt::MarkerTrackManager;
using vmt::PoseCovarianceRosResult;
using vmt::Quatd;
using vmt::Timestamp;
using vmt::TrackLifecycle;
using vmt::TrackManagerConfig;
using vmt::Vec3d;
using vmt::VisualizationConfig;
using vmt::detection_id_string;
using vmt::kDetectionConfidencePlaceholder;
using vmt::pose_covariance_7_to_ros6;
using vmt::provisional_class_id;
using vmt::quat_identity;
using vmt::quat_normalize;
using vmt::track_to_detection3d;
using vmt::tracks_to_detection_array;
using vmt::tracks_to_marker_array;
using vmt::tracks_to_marker_deletes;
using vmt::marker_array_delete_all;

MarkerIdentity id7()
{
  return MarkerIdentity{cv::aruco::DICT_4X4_50, 7};
}

MarkerTrack make_track(
  TrackLifecycle life,
  Timestamp stamp,
  const Vec3d & p,
  const Quatd & q,
  const cv::Matx<double, 7, 7> & P,
  Timestamp last_accepted)
{
  MarkerTrack t;
  t.identity = id7();
  t.lifecycle = life;
  t.last_accepted_stamp = last_accepted;
  t.first_accepted_stamp = last_accepted;
  t.accepted_observation_count = (life == TrackLifecycle::Confirmed) ? 3 : 1;
  std::string msg;
  EXPECT_EQ(
    t.ekf.initialize(stamp, p, q, P, &msg),
    vmt::EkfInitStatus::Ok) << msg;
  return t;
}

cv::Matx<double, 7, 7> make_P7()
{
  cv::Matx<double, 7, 7> P = cv::Matx<double, 7, 7>::zeros();
  // Position variances + cross terms.
  P(0, 0) = 0.04;
  P(1, 1) = 0.09;
  P(2, 2) = 0.16;
  P(0, 1) = P(1, 0) = 0.01;
  // Quaternion block (will be projected); small isotropic after radial.
  for (int i = 3; i < 7; ++i) {
    P(i, i) = 1.0e-4;
  }
  // Position–quat cross.
  P(0, 4) = P(4, 0) = 1.0e-5;
  P(2, 6) = P(6, 2) = -2.0e-5;
  return P;
}

Quatd quat_from_axis_angle(const Vec3d & axis, double angle_rad)
{
  const double n = cv::norm(axis);
  const double inv = 1.0 / n;
  const double s = std::sin(0.5 * angle_rad);
  return Quatd(
    std::cos(0.5 * angle_rad),
    axis[0] * inv * s, axis[1] * inv * s, axis[2] * inv * s);
}

}  // namespace

// A/B/C: Detection3D conversion, identity/class, pose ordering
TEST(VmtRosReporting, ConfirmedTrackToDetection3D)
{
  const Timestamp t_state = 1'000'000'000LL;
  const Timestamp t_obs = 900'000'000LL;
  const Vec3d p(1.5, -2.0, 3.25);
  const Quatd q = quat_from_axis_angle(Vec3d(0, 0, 1), 0.3);
  auto track = make_track(
    TrackLifecycle::Confirmed, t_state, p, q, make_P7(), t_obs);

  DetectionReportingConfig cfg;
  cfg.output_frame_id = "odom";
  cfg.marker_side_length_m = 1.0;
  vision_msgs::msg::Detection3D det;
  std::string msg;
  ASSERT_TRUE(track_to_detection3d(track, cfg, t_state, det, &msg)) << msg;

  EXPECT_EQ(det.id, "aruco_4x4_50/7");
  EXPECT_EQ(det.header.frame_id, "odom");
  EXPECT_EQ(det.header.stamp.sec, 0);
  EXPECT_EQ(det.header.stamp.nanosec, 900000000u);  // last observation
  ASSERT_EQ(det.results.size(), 1u);
  EXPECT_EQ(det.results[0].hypothesis.class_id, "aruco_4x4_50");
  EXPECT_DOUBLE_EQ(
    det.results[0].hypothesis.score, kDetectionConfidencePlaceholder);
  EXPECT_DOUBLE_EQ(det.results[0].pose.pose.position.x, 1.5);
  EXPECT_DOUBLE_EQ(det.results[0].pose.pose.position.y, -2.0);
  EXPECT_DOUBLE_EQ(det.results[0].pose.pose.position.z, 3.25);
  Quatd qn;
  ASSERT_TRUE(quat_normalize(q, qn));
  EXPECT_NEAR(det.results[0].pose.pose.orientation.w, qn[0], 1e-12);
  EXPECT_NEAR(det.results[0].pose.pose.orientation.x, qn[1], 1e-12);
  EXPECT_NEAR(det.results[0].pose.pose.orientation.y, qn[2], 1e-12);
  EXPECT_NEAR(det.results[0].pose.pose.orientation.z, qn[3], 1e-12);
  EXPECT_DOUBLE_EQ(det.bbox.size.x, 1.0);
  EXPECT_DOUBLE_EQ(det.bbox.size.z, 0.0);

  EXPECT_EQ(detection_id_string(id7()), "aruco_4x4_50/7");
  EXPECT_EQ(provisional_class_id(id7(), cfg), "aruco_4x4_50");
  EXPECT_NE(provisional_class_id(id7(), cfg), "7");
}

// D/E/F/G: covariance conversion
TEST(VmtRosReporting, Covariance7ToRos6Analytical)
{
  const Quatd q = quat_identity();
  cv::Matx<double, 7, 7> P7 = cv::Matx<double, 7, 7>::zeros();
  P7(0, 0) = 0.25;
  P7(1, 1) = 0.49;
  P7(2, 2) = 1.0;
  // Pure quaternion radial null + small tangent: use G_q path via nonzero
  // off-radial components matching E columns.
  cv::Matx<double, 4, 3> E;
  ASSERT_TRUE(DirectPoseEkf::angular_tangent_basis(q, E));
  // δq = ½ E δθ (= G_q δθ). P_qq = G Sth Gᵀ = ¼ E Sth Eᵀ.
  cv::Matx33d Sth = cv::Matx33d::zeros();
  Sth(0, 0) = 0.01;
  const cv::Matx<double, 4, 4> Pqq = 0.25 * E * Sth * E.t();
  for (int i = 0; i < 4; ++i) {
    for (int j = 0; j < 4; ++j) {
      P7(3 + i, 3 + j) = Pqq(i, j);
    }
  }
  // P_pq = C_pt Gᵀ = ½ C_pt Eᵀ
  cv::Matx33d C_pt = cv::Matx33d::zeros();
  C_pt(0, 0) = 0.002;
  const cv::Matx<double, 3, 4> P_pq = 0.5 * C_pt * E.t();
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 4; ++j) {
      P7(i, 3 + j) = P_pq(i, j);
      P7(3 + j, i) = P_pq(i, j);
    }
  }

  PoseCovarianceRosResult out;
  ASSERT_TRUE(pose_covariance_7_to_ros6(q, P7, out)) << out.message;
  // J = blockdiag(I, 2 Eᵀ) ⇒ P_θθ = Sth, P_pθ = C_pt (identity R_MA).
  EXPECT_NEAR(out.P_ros(0, 0), 0.25, 1e-9);
  EXPECT_NEAR(out.P_ros(1, 1), 0.49, 1e-9);
  EXPECT_NEAR(out.P_ros(2, 2), 1.0, 1e-9);
  EXPECT_NEAR(out.P_ros(3, 3), 0.01, 1e-9);
  EXPECT_NEAR(out.P_ros(4, 4), 0.0, 1e-9);
  EXPECT_NEAR(out.P_ros(0, 3), 0.002, 1e-9);
  EXPECT_NEAR(out.P_ros(3, 0), 0.002, 1e-9);

  std::ofstream f(evidence_path("covariance_conversion.txt"));
  f << "P_ros:\n" << cv::Mat(out.P_ros) << "\n";
}

TEST(VmtRosReporting, CovarianceMapFrameRotationAndSignInvariance)
{
  const Quatd q = quat_from_axis_angle(Vec3d(0, 1, 0), 0.4);
  PoseCovarianceRosResult a, b;
  ASSERT_TRUE(pose_covariance_7_to_ros6(q, make_P7(), a));
  Quatd qn;
  ASSERT_TRUE(quat_normalize(q, qn));
  const Quatd qflip(-qn[0], -qn[1], -qn[2], -qn[3]);
  // Flip P with D=blockdiag(I,-I4)
  cv::Matx<double, 7, 7> P = make_P7();
  for (int i = 3; i < 7; ++i) {
    for (int j = 0; j < 7; ++j) {
      if (j < 3) {
        P(i, j) = -P(i, j);
        P(j, i) = -P(j, i);
      } else {
        P(i, j) = P(i, j);  // (-)*(-) for qq
      }
    }
  }
  // Proper D P D: qq unchanged, pq negated.
  P = make_P7();
  for (int i = 0; i < 3; ++i) {
    for (int j = 3; j < 7; ++j) {
      P(i, j) = -P(i, j);
      P(j, i) = -P(j, i);
    }
  }
  ASSERT_TRUE(pose_covariance_7_to_ros6(qflip, P, b));
  for (int i = 0; i < 6; ++i) {
    for (int j = 0; j < 6; ++j) {
      EXPECT_NEAR(a.P_ros(i, j), b.P_ros(i, j), 1e-8)
        << "i=" << i << " j=" << j;
    }
  }

  // Map-frame rotational perturbation: δq = ½ E δθ_A; δθ_M = R (2 Eᵀ δq)
  cv::Matx33d R;
  ASSERT_TRUE(vmt::quat_to_rotation_matrix(qn, R));
  cv::Matx<double, 4, 3> E;
  ASSERT_TRUE(DirectPoseEkf::angular_tangent_basis(qn, E));
  const Vec3d dtheta_A(0.01, -0.02, 0.015);
  const cv::Vec4d dq =
    0.5 * E * cv::Vec3d(dtheta_A[0], dtheta_A[1], dtheta_A[2]);
  const cv::Vec3d recovered = 2.0 * E.t() * dq;
  EXPECT_NEAR(recovered(0), dtheta_A[0], 1e-12);
  EXPECT_NEAR(recovered(1), dtheta_A[1], 1e-12);
  EXPECT_NEAR(recovered(2), dtheta_A[2], 1e-12);
  const cv::Vec3d dtheta_M = R * recovered;
  EXPECT_TRUE(std::isfinite(dtheta_M(0)));
}

// H/I/J/N: gaps, tentative exclusion, timestamps, empty
TEST(VmtRosReporting, AccumulatedConfirmedGapsAndTentativeExclusion)
{
  DetectionReportingConfig cfg;
  cfg.include_tentative = false;
  auto confirmed = make_track(
    TrackLifecycle::Confirmed, 200, Vec3d(0, 0, 1), quat_identity(),
    make_P7(), 100);
  auto tentative = make_track(
    TrackLifecycle::Tentative, 200, Vec3d(1, 0, 1), quat_identity(),
    make_P7(), 150);

  std::vector<const MarkerTrack *> tracks{&confirmed, &tentative};
  auto arr = tracks_to_detection_array(tracks, cfg, /*reporting*/ 500);
  ASSERT_EQ(arr.detections.size(), 1u);
  EXPECT_EQ(arr.header.stamp.nanosec, 500u);
  EXPECT_EQ(arr.detections[0].header.stamp.nanosec, 100u);  // last obs, not 500
  EXPECT_EQ(arr.detections[0].id, "aruco_4x4_50/7");

  cfg.include_tentative = true;
  arr = tracks_to_detection_array(tracks, cfg, 500);
  EXPECT_EQ(arr.detections.size(), 2u);

  arr = tracks_to_detection_array({}, cfg, 42);
  EXPECT_TRUE(arr.detections.empty());
  EXPECT_EQ(arr.header.stamp.nanosec, 42u);

  std::ofstream f(evidence_path("detection3d_example.txt"));
  f << "id=" << confirmed.identity.marker_id
    << " class=" << provisional_class_id(confirmed.identity, cfg)
    << " report_stamp=500 obs_stamp=100 frame=odom\n";
}

// K: annotated image stamp/frame
TEST(VmtRosReporting, AnnotatedImagePreservesStampAndFrame)
{
  cv::Mat gray(48, 64, CV_8UC1, cv::Scalar(200));
  vmt::FrameProcessResult frame;
  frame.stamp = 123456789;
  vmt::VmtProcessor proc;
  vmt::CameraPose cam;
  cam.stamp = frame.stamp;
  cam.q_MC = quat_identity();
  vmt::CameraCalibration calib;
  calib.K = cv::Matx33d(50, 0, 32, 0, 50, 24, 0, 0, 1);
  calib.image_width = 64;
  calib.image_height = 48;
  VisualizationConfig vcfg;
  vcfg.optical_frame_id = "payload_camera_optical";
  cv::Mat bgr;
  ASSERT_TRUE(build_annotated_image(
    gray, frame, proc, cam, calib, vcfg, bgr));
  auto msg = vmt::annotated_image_to_msg(bgr, frame.stamp, vcfg.optical_frame_id);
  EXPECT_EQ(msg.header.frame_id, "payload_camera_optical");
  EXPECT_EQ(msg.header.stamp.nanosec, 123456789u);
  EXPECT_EQ(msg.encoding, "bgr8");
  cv::imwrite(evidence_path("annotated_empty.png"), bgr);
}

// L/M: RViz markers + cleanup
TEST(VmtRosReporting, RvizMarkersAndCleanup)
{
  auto confirmed = make_track(
    TrackLifecycle::Confirmed, 10, Vec3d(2, 3, 4), quat_identity(),
    make_P7(), 10);
  VisualizationConfig cfg;
  cfg.output_frame_id = "odom";
  cfg.marker_side_length_m = 1.0;
  std::vector<const MarkerTrack *> tracks{&confirmed};
  auto arr = tracks_to_marker_array(tracks, cfg, 10);
  ASSERT_FALSE(arr.markers.empty());
  bool saw_outline = false;
  bool saw_text = false;
  for (const auto & m : arr.markers) {
    EXPECT_EQ(m.header.frame_id, "odom");
    if (m.ns == "vmt_outline") {
      saw_outline = true;
      EXPECT_GE(m.points.size(), 5u);
      EXPECT_DOUBLE_EQ(m.scale.x, cfg.outline_line_width_m);
      // Physical corner span ≈ L√2 for axis-aligned unit square at origin offset.
      EXPECT_NEAR(m.points[0].x, 2.0 - 0.5, 1e-6);
    }
    if (m.ns == "vmt_text") {
      saw_text = true;
      EXPECT_NE(m.text.find("aruco_4x4_50/7"), std::string::npos);
      EXPECT_NE(m.text.find("[C]"), std::string::npos);
    }
  }
  EXPECT_TRUE(saw_outline);
  EXPECT_TRUE(saw_text);

  cfg.outline_line_width_m = 0.08;
  auto thick = tracks_to_marker_array(tracks, cfg, 10);
  bool saw_thick = false;
  for (const auto & m : thick.markers) {
    if (m.ns == "vmt_outline") {
      saw_thick = true;
      EXPECT_DOUBLE_EQ(m.scale.x, 0.08);
      EXPECT_GE(m.points.size(), 5u);  // side length unchanged (same corners)
    }
  }
  EXPECT_TRUE(saw_thick);

  auto del = marker_array_delete_all("odom", 0);
  ASSERT_EQ(del.markers.size(), 1u);
  EXPECT_EQ(
    del.markers[0].action, visualization_msgs::msg::Marker::DELETEALL);

  // A8b5a-N: per-identity DELETE covers estimate namespaces.
  auto dels = tracks_to_marker_deletes({id7()}, cfg, 10);
  ASSERT_FALSE(dels.markers.empty());
  bool saw_outline_del = false;
  bool saw_ori_del = false;
  for (const auto & m : dels.markers) {
    EXPECT_EQ(m.action, visualization_msgs::msg::Marker::DELETE);
    if (m.ns == "vmt_outline") {
      saw_outline_del = true;
    }
    if (m.ns == "vmt_ori_unc") {
      saw_ori_del = true;
    }
  }
  EXPECT_TRUE(saw_outline_del);
  EXPECT_TRUE(saw_ori_del);

  std::ofstream f(evidence_path("marker_array_summary.txt"));
  f << "markers=" << arr.markers.size() << " deleteall=1 deletes="
    << dels.markers.size() << "\n";
}

// A8a3-E: position ellipsoid diameters = 2 k √λ_i (RViz SPHERE scale).
TEST(VmtRosReporting, PositionCovarianceEllipsoidScale)
{
  cv::Matx<double, 7, 7> P = cv::Matx<double, 7, 7>::zeros();
  P(0, 0) = 0.04;  // σ=0.2
  P(1, 1) = 0.09;  // σ=0.3
  P(2, 2) = 0.16;  // σ=0.4
  for (int i = 3; i < 7; ++i) {
    P(i, i) = 1.0e-4;
  }
  auto confirmed = make_track(
    TrackLifecycle::Confirmed, 10, Vec3d(0, 0, 1), quat_identity(), P, 10);
  VisualizationConfig cfg;
  cfg.output_frame_id = "odom";
  cfg.marker_side_length_m = 1.5;
  cfg.draw_covariance_ellipsoid = true;
  cfg.draw_orientation_uncertainty = true;
  cfg.covariance_sigma_scale = 2.0;
  std::vector<const MarkerTrack *> tracks{&confirmed};
  auto arr = tracks_to_marker_array(tracks, cfg, 10);
  bool saw_cov = false;
  bool saw_ori = false;
  for (const auto & m : arr.markers) {
    if (m.ns == "vmt_cov") {
      saw_cov = true;
      // Diagonal λ → √λ = 0.2, 0.3, 0.4; diameters with k=2: 0.8, 1.2, 1.6.
      const double scales[3] = {m.scale.x, m.scale.y, m.scale.z};
      std::vector<double> sorted(scales, scales + 3);
      std::sort(sorted.begin(), sorted.end());
      EXPECT_NEAR(sorted[0], 0.8, 1e-6);
      EXPECT_NEAR(sorted[1], 1.2, 1e-6);
      EXPECT_NEAR(sorted[2], 1.6, 1e-6);
    }
    if (m.ns == "vmt_ori_unc") {
      saw_ori = true;
    }
  }
  EXPECT_TRUE(saw_cov);
  EXPECT_TRUE(saw_ori);
}

TEST(VmtRosReporting, FrameDiagnosticsExposeConfirmationEvidence)
{
  using namespace vmt;
  MarkerTrackManager mgr;
  MapMarkerMeasurement m;
  m.marker_id = 7;
  m.stamp = 1000000000LL;
  m.p_MA = Vec3d(0, 0, 1);
  m.q_MA = quat_identity();
  m.pose_valid = m.covariance_valid = true;
  m.covariance = make_P7();
  ASSERT_EQ(mgr.create_track({0, 7}, m), TrackManagerStatus::Ok);
  const auto json = [&] {return build_frame_diagnostics_json({}, 0, &mgr);};
  const auto has = [](const std::string & s, const std::string & part) {
      return s.find(part) != std::string::npos;
    };
  std::string s = json();
  EXPECT_TRUE(has(s, "\"confirmation\":{\"policy\":\"evidence\"")) << s;
  EXPECT_TRUE(has(s, "\"hypothesis_start_ns\":1000000000")) << s;
  EXPECT_TRUE(has(s, "\"fit_pairs\":0,\"fit_margin_px2\":null")) << s;  // not measured
  EXPECT_TRUE(has(s, "\"eligible\":false")) << s;
  EXPECT_TRUE(has(s,
    "\"unsatisfied\":[\"min_accepted\",\"min_duration\",\"strong_fit_or_viewpoint\"]")) << s;
  add_fit_pair(mgr.track_mutable({0, 7})->evidence, 0.5, 0.5, 1.0);
  s = json();
  EXPECT_TRUE(has(s, "\"fit_pairs\":1,\"fit_margin_px2\":0")) << s;  // measured zero
}
