// End-to-end image-to-track tests (VMT-IMPL-A6c).
// Uses rendered ArUco patterns; GT for evaluation only.

#include "aruco_diagnostics.hpp"
#include "camera_extrinsics.hpp"
#include "camera_pose_query.hpp"
#include "marker_geometry.hpp"
#include "quat_math.hpp"
#include "rodrigues_quat.hpp"
#include "vmt_processor.hpp"

#include <opencv2/aruco.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <map>
#include <random>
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

using vmt::CameraCalibration;
using vmt::CameraPose;
using vmt::DistortionModel;
using vmt::FrameProcessResult;
using vmt::FrameStatus;
using vmt::MarkerIdentity;
using vmt::MarkerProjectionResult;
using vmt::ObservationPipelineStatus;
using vmt::ProjectionFovStatus;
using vmt::ProjectionStatus;
using vmt::Quatd;
using vmt::Timestamp;
using vmt::TrackLifecycle;
using vmt::Vec3d;
using vmt::VmtProcessor;
using vmt::VmtProcessorConfig;
using vmt::make_provisional_processor_config;
using vmt::quat_identity;
using vmt::quat_multiply;
using vmt::quat_to_rotation_matrix;
using vmt::rodrigues_to_quat;
using vmt::seconds_to_timestamp;
using vmt::square_marker_object_points_vec;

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
  Quatd aa, bb;
  EXPECT_TRUE(vmt::quat_normalize(a, aa));
  EXPECT_TRUE(vmt::quat_normalize(b, bb));
  bb = vmt::quat_align_sign(bb, aa);
  double d = aa[0] * bb[0] + aa[1] * bb[1] + aa[2] * bb[2] + aa[3] * bb[3];
  d = std::max(-1.0, std::min(1.0, d));
  return 2.0 * std::acos(d) * 180.0 / CV_PI;
}

bool rotation_matrix_to_quat(const cv::Matx33d & R, Quatd & q_out)
{
  cv::Mat rvec;
  cv::Rodrigues(cv::Mat(R), rvec);
  return rodrigues_to_quat(
    Vec3d(rvec.at<double>(0), rvec.at<double>(1), rvec.at<double>(2)), q_out);
}

CameraCalibration make_calib(
  int w = 640, int h = 480, double f = 800.0,
  const std::vector<double> & dist = {},
  DistortionModel model = DistortionModel::None)
{
  CameraCalibration c;
  c.K = cv::Matx33d(f, 0, w * 0.5, 0, f, h * 0.5, 0, 0, 1);
  c.dist_coeffs = dist;
  c.distortion_model = model;
  c.image_width = w;
  c.image_height = h;
  return c;
}

// Camera at p_MC with optical +Z along `forward` (normalized internally).
CameraPose make_cam(
  Timestamp stamp, const Vec3d & p_MC, const Vec3d & forward,
  const Vec3d & up_hint = Vec3d(0, -1, 0))
{
  CameraPose cam;
  cam.stamp = stamp;
  cam.p_MC = p_MC;
  const Vec3d z = forward / cv::norm(forward);
  Vec3d up = up_hint;
  if (std::abs(z.dot(up)) > 0.95) {
    up = Vec3d(0, 0, 1);
  }
  // OpenCV optical: x right, y down, z forward.
  Vec3d x = z.cross(up);  // if up ~ (0,-1,0) and z~(0,0,1) → x~(1,0,0)
  if (cv::norm(x) < 1e-9) {
    x = Vec3d(1, 0, 0);
  }
  x = x / cv::norm(x);
  const Vec3d y = z.cross(x);
  cv::Matx33d R_MC;
  for (int i = 0; i < 3; ++i) {
    R_MC(i, 0) = x[i];
    R_MC(i, 1) = y[i];
    R_MC(i, 2) = z[i];
  }
  EXPECT_TRUE(rotation_matrix_to_quat(R_MC, cam.q_MC));
  return cam;
}

// Frontal camera at origin looking +Z (OpenCV optical / map-aligned for tests).
CameraPose make_cam_identity(Timestamp stamp, const Vec3d & p_MC = Vec3d(0, 0, 0))
{
  return make_cam(stamp, p_MC, Vec3d(0, 0, 1), Vec3d(0, -1, 0));
}

cv::Mat make_marker_bitmap(int id, int side_px, int margin_px)
{
  cv::Mat marker;
  cv::aruco::drawMarker(
    cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50), id, side_px,
    marker, 1);
  cv::Mat patch(
    side_px + 2 * margin_px, side_px + 2 * margin_px, CV_8UC1, cv::Scalar(255));
  marker.copyTo(patch(cv::Rect(margin_px, margin_px, side_px, side_px)));
  return patch;
}

bool project_marker_corners_gt(
  const Vec3d & p_MA, const Quatd & q_MA, double side,
  const CameraPose & cam, const CameraCalibration & calib,
  std::array<cv::Point2f, 4> & uv_out)
{
  cv::Matx33d R_MC, R_MA;
  if (!quat_to_rotation_matrix(cam.q_MC, R_MC) ||
    !quat_to_rotation_matrix(q_MA, R_MA))
  {
    return false;
  }
  const auto obj = square_marker_object_points_vec(side);
  std::vector<cv::Point3d> p_C;
  for (const auto & paj : obj) {
    const Vec3d p_Aj(paj.x, paj.y, paj.z);
    const Vec3d p_Cj = R_MC.t() * (p_MA + R_MA * p_Aj - cam.p_MC);
    if (!(p_Cj[2] > 0.05)) {
      return false;
    }
    p_C.push_back(cv::Point3d(p_Cj[0], p_Cj[1], p_Cj[2]));
  }
  std::vector<cv::Point2d> img;
  cv::projectPoints(
    p_C, cv::Vec3d(0, 0, 0), cv::Vec3d(0, 0, 0), cv::Mat(calib.K),
    vmt::distortion_coeffs_mat(calib), img);
  for (int i = 0; i < 4; ++i) {
    uv_out[static_cast<std::size_t>(i)] = cv::Point2f(
      static_cast<float>(img[static_cast<std::size_t>(i)].x),
      static_cast<float>(img[static_cast<std::size_t>(i)].y));
  }
  return true;
}

void warp_marker_into(
  cv::Mat & gray, int id, const std::array<cv::Point2f, 4> & dst)
{
  const cv::Mat patch = make_marker_bitmap(id, 200, 50);
  std::vector<cv::Point2f> src = {
    {0.f, 0.f},
    {static_cast<float>(patch.cols - 1), 0.f},
    {static_cast<float>(patch.cols - 1), static_cast<float>(patch.rows - 1)},
    {0.f, static_cast<float>(patch.rows - 1)}};
  std::vector<cv::Point2f> dstv(dst.begin(), dst.end());
  const cv::Mat H = cv::getPerspectiveTransform(src, dstv);
  cv::Mat warped;
  cv::warpPerspective(
    patch, warped, H, gray.size(), cv::INTER_LINEAR, cv::BORDER_CONSTANT,
    cv::Scalar(255));
  for (int r = 0; r < gray.rows; ++r) {
    const uint8_t * wr = warped.ptr<uint8_t>(r);
    uint8_t * gr = gray.ptr<uint8_t>(r);
    for (int c = 0; c < gray.cols; ++c) {
      if (wr[c] < 250) {
        gr[c] = wr[c];
      }
    }
  }
}

bool render_marker(
  cv::Mat & gray, int id, const Vec3d & p_MA, const Quatd & q_MA, double side,
  const CameraPose & cam, const CameraCalibration & calib)
{
  std::array<cv::Point2f, 4> uv;
  if (!project_marker_corners_gt(p_MA, q_MA, side, cam, calib, uv)) {
    return false;
  }
  double min_edge = 1e9;
  for (int i = 0; i < 4; ++i) {
    const auto & p = uv[static_cast<std::size_t>(i)];
    if (p.x < 8 || p.y < 8 || p.x > calib.image_width - 8 ||
      p.y > calib.image_height - 8)
    {
      return false;
    }
    const auto & q = uv[static_cast<std::size_t>((i + 1) % 4)];
    min_edge = std::min(
      min_edge, static_cast<double>(cv::norm(cv::Point2f(p.x - q.x, p.y - q.y))));
  }
  if (min_edge < 40.0) {
    return false;
  }
  warp_marker_into(gray, id, uv);
  return true;
}

MarkerIdentity id_of(int mid)
{
  return MarkerIdentity{cv::aruco::DICT_4X4_50, mid};
}

void paste_marker(cv::Mat & gray, int id, int x, int y, int side_px = 140)
{
  const cv::Mat patch = make_marker_bitmap(id, side_px, 35);
  ASSERT_LE(x + patch.cols, gray.cols);
  ASSERT_LE(y + patch.rows, gray.rows);
  patch.copyTo(gray(cv::Rect(x, y, patch.cols, patch.rows)));
}

// Metric side length corresponding to a pasted marker of side_px (excl. margin)
// at approximate depth z for the given focal length (order-of-magnitude only;
// used so PnP recovers a plausible scale for pipeline wiring tests).
double pasted_side_for_depth(double f_px, double side_px, double z_m)
{
  return side_px * z_m / f_px;
}

}  // namespace

TEST(VmtProcessor, A_SingleFrameProcessing)
{
  const CameraCalibration calib = make_calib();
  const Timestamp t0 = seconds_to_timestamp(1.0);
  const CameraPose cam = make_cam_identity(t0);
  // Decodable paste; metric size matched to ~1.8 m depth for f=800.
  const double side = pasted_side_for_depth(800.0, 140.0, 1.8);

  cv::Mat img(calib.image_height, calib.image_width, CV_8UC1, cv::Scalar(255));
  paste_marker(img, 7, 200, 120, 140);

  VmtProcessorConfig cfg = make_provisional_processor_config();
  cfg.marker_side_length = side;
  cfg.track_manager.candidate_selection.require_disambiguation_if_init_ambiguous =
    false;
  VmtProcessor proc(cfg);

  FrameProcessResult fr;
  ASSERT_EQ(proc.process_frame(img, t0, calib, cam, fr), FrameStatus::Ok)
    << fr.message;
  EXPECT_GE(fr.decoded_count, 1) << "decoded=" << fr.decoded_count;
  EXPECT_GE(fr.initialized_count, 1);
  ASSERT_TRUE(proc.tracks().has_track(id_of(7)));
  EXPECT_GT(proc.tracks().track(id_of(7))->ekf.state().p[2], 0.5);
}

TEST(VmtProcessor, B_MultipleMarkers)
{
  const CameraCalibration calib = make_calib(960, 720, 900);
  const Timestamp t0 = seconds_to_timestamp(2.0);
  const CameraPose cam = make_cam_identity(t0);
  const double side = pasted_side_for_depth(900.0, 120.0, 2.0);

  cv::Mat img(calib.image_height, calib.image_width, CV_8UC1, cv::Scalar(255));
  paste_marker(img, 3, 60, 80, 120);
  paste_marker(img, 12, 400, 100, 140);
  paste_marker(img, 21, 700, 420, 110);

  VmtProcessorConfig cfg = make_provisional_processor_config();
  cfg.marker_side_length = side;
  cfg.track_manager.candidate_selection.require_disambiguation_if_init_ambiguous =
    false;
  VmtProcessor proc(cfg);
  FrameProcessResult fr;
  ASSERT_EQ(proc.process_frame(img, t0, calib, cam, fr), FrameStatus::Ok);
  EXPECT_GE(fr.initialized_count, 2);
  EXPECT_EQ(static_cast<int>(proc.tracks().size()), fr.initialized_count);
  EXPECT_TRUE(proc.tracks().has_track(id_of(3)));
  EXPECT_TRUE(proc.tracks().has_track(id_of(12)));

  cv::Mat bgr;
  cv::cvtColor(img, bgr, cv::COLOR_GRAY2BGR);
  vmt::draw_marker_observations(bgr, fr.detections);
  cv::imwrite(evidence_path("multi_marker_frame.png"), bgr);
}

TEST(VmtProcessor, C_RepeatedObservationsLifecycle)
{
  const CameraCalibration calib = make_calib();
  const double side = pasted_side_for_depth(800.0, 140.0, 1.8);

  VmtProcessorConfig cfg = make_provisional_processor_config();
  cfg.marker_side_length = side;
  cfg.track_manager.confirmation.policy = vmt::ConfirmationPolicy::LegacyCount;
  cfg.track_manager.confirmation_accepted_count = 2;
  cfg.track_manager.candidate_selection.confirmation_accepted_count = 2;
  cfg.track_manager.candidate_selection.require_disambiguation_if_init_ambiguous =
    false;
  // Paste jitter is not calibrated measurement noise — gate off for lifecycle.
  cfg.track_manager.candidate_selection.enable_nis_gate = false;
  VmtProcessor proc(cfg);

  std::ofstream hist(evidence_path("observation_history.csv"));
  hist << "k,stamp,decoded,accepted,rejected,lifecycle,accepted_count\n";

  for (int k = 0; k < 4; ++k) {
    const Timestamp tk = seconds_to_timestamp(0.2 * k);
    const CameraPose cam = make_cam_identity(tk);
    cv::Mat img(calib.image_height, calib.image_width, CV_8UC1, cv::Scalar(255));
    paste_marker(img, 5, 200 + 2 * k, 130 + k, 140);
    FrameProcessResult fr;
    ASSERT_EQ(proc.process_frame(img, tk, calib, cam, fr), FrameStatus::Ok);
    ASSERT_TRUE(proc.tracks().has_track(id_of(5)));
    const auto * tr = proc.tracks().track(id_of(5));
    hist << k << "," << tk << "," << fr.decoded_count << ","
         << fr.accepted_correction_count << "," << fr.rejected_observation_count
         << "," << static_cast<int>(tr->lifecycle) << ","
         << tr->accepted_observation_count << "\n";
  }
  EXPECT_GE(proc.tracks().track(id_of(5))->accepted_observation_count, 2);
  EXPECT_EQ(
    proc.tracks().track(id_of(5))->lifecycle, TrackLifecycle::Confirmed);
}

TEST(VmtProcessor, D_ChangingViewpoint)
{
  // Slightly oblique marker reduces IPPE confusion vs pure frontal.
  const CameraCalibration calib = make_calib();
  const double side = 0.35;
  const Vec3d p_gt(0.0, 0.0, 1.9);
  const Quatd q_gt = quat_from_axis_angle(Vec3d(1, 0, 0), 0.25);

  VmtProcessorConfig cfg = make_provisional_processor_config();
  cfg.marker_side_length = side;
  cfg.track_manager.candidate_selection.require_disambiguation_if_init_ambiguous =
    false;
  cfg.track_manager.candidate_selection.enable_nis_gate = false;
  VmtProcessor proc(cfg);

  const std::vector<Vec3d> cams = {
    Vec3d(0.0, 0.0, 0.0),
    Vec3d(0.12, 0.05, 0.0),
    Vec3d(-0.10, -0.08, 0.05),
  };
  std::ofstream f(evidence_path("viewpoint_errors.csv"));
  f << "k,decoded,has_track,pos_err,rot_err_deg\n";
  int ok_views = 0;
  for (std::size_t k = 0; k < cams.size(); ++k) {
    const Timestamp tk = seconds_to_timestamp(0.5 * static_cast<double>(k));
    const CameraPose cam = make_cam_identity(tk, cams[k]);
    cv::Mat img(calib.image_height, calib.image_width, CV_8UC1, cv::Scalar(220));
    if (!render_marker(img, 9, p_gt, q_gt, side, cam, calib)) {
      continue;
    }
    FrameProcessResult fr;
    ASSERT_EQ(proc.process_frame(img, tk, calib, cam, fr), FrameStatus::Ok);
    const bool has = proc.tracks().has_track(id_of(9));
    double pe = -1.0;
    double re = -1.0;
    if (has) {
      pe = cv::norm(proc.tracks().track(id_of(9))->ekf.state().p - p_gt);
      re = quat_angle_deg(proc.tracks().track(id_of(9))->ekf.state().q, q_gt);
      // Identity retained across viewpoints (GT metrics are diagnostic only).
      EXPECT_EQ(proc.tracks().track(id_of(9))->identity.marker_id, 9);
      EXPECT_GT(proc.tracks().track(id_of(9))->ekf.state().p[2], 0.3);
      ++ok_views;
    }
    f << k << "," << fr.decoded_count << "," << has << "," << pe << "," << re
      << "\n";
  }
  EXPECT_GE(ok_views, 1);
}

TEST(VmtProcessor, E_ObservationGapAndRevisit)
{
  const CameraCalibration calib = make_calib();
  const double side = pasted_side_for_depth(800.0, 140.0, 1.8);

  VmtProcessorConfig cfg = make_provisional_processor_config();
  cfg.marker_side_length = side;
  cfg.track_manager.candidate_selection.require_disambiguation_if_init_ambiguous =
    false;
  cfg.track_manager.candidate_selection.enable_nis_gate = false;
  cfg.track_manager.confirmation.policy = vmt::ConfirmationPolicy::LegacyCount;
  cfg.track_manager.confirmation_accepted_count = 1;
  cfg.track_manager.candidate_selection.confirmation_accepted_count = 1;
  VmtProcessor proc(cfg);

  const Timestamp t0 = seconds_to_timestamp(0.0);
  CameraPose cam0 = make_cam_identity(t0);
  cv::Mat img0(calib.image_height, calib.image_width, CV_8UC1, cv::Scalar(255));
  paste_marker(img0, 11, 210, 130, 140);
  FrameProcessResult fr0;
  ASSERT_EQ(proc.process_frame(img0, t0, calib, cam0, fr0), FrameStatus::Ok);
  ASSERT_TRUE(proc.tracks().has_track(id_of(11)));
  EXPECT_EQ(proc.tracks().track(id_of(11))->lifecycle, TrackLifecycle::Confirmed);

  for (int k = 1; k <= 3; ++k) {
    const Timestamp tk = seconds_to_timestamp(1.0 * k);
    CameraPose cam = make_cam_identity(tk);
    cv::Mat blank(calib.image_height, calib.image_width, CV_8UC1, cv::Scalar(255));
    FrameProcessResult fr;
    ASSERT_EQ(proc.process_frame(blank, tk, calib, cam, fr), FrameStatus::Ok);
    EXPECT_EQ(fr.decoded_count, 0);
    EXPECT_TRUE(proc.tracks().has_track(id_of(11)));
    EXPECT_EQ(
      proc.tracks().track(id_of(11))->lifecycle, TrackLifecycle::Confirmed);
  }

  const Timestamp t_back = seconds_to_timestamp(5.0);
  CameraPose cam_b = make_cam_identity(t_back);
  cv::Mat img_b(calib.image_height, calib.image_width, CV_8UC1, cv::Scalar(255));
  paste_marker(img_b, 11, 215, 135, 140);
  FrameProcessResult frb;
  ASSERT_EQ(proc.process_frame(img_b, t_back, calib, cam_b, frb), FrameStatus::Ok);
  EXPECT_GE(frb.accepted_correction_count, 1);
  EXPECT_EQ(proc.tracks().track(id_of(11))->accepted_observation_count, 2);

  MarkerProjectionResult proj;
  ASSERT_EQ(
    proc.project_track(id_of(11), cam_b, calib, proj), ProjectionStatus::Ok);
  EXPECT_TRUE(proj.all_positive_depth);

  std::ofstream rv(evidence_path("revisit_results.csv"));
  rv << "accepted_count,lifecycle,proj_fov\n";
  rv << proc.tracks().track(id_of(11))->accepted_observation_count << ","
     << static_cast<int>(proc.tracks().track(id_of(11))->lifecycle) << ","
     << static_cast<int>(proj.fov) << "\n";
}

TEST(VmtProcessor, F_DuplicatePhysicalObservations)
{
  const CameraCalibration calib = make_calib(800, 600, 700);
  const Timestamp t0 = seconds_to_timestamp(3.0);
  CameraPose cam;
  cam.stamp = t0;
  cam.p_MC = Vec3d(0, 0, 0);
  cam.q_MC = quat_identity();

  cv::Mat img(calib.image_height, calib.image_width, CV_8UC1, cv::Scalar(255));
  // Two physical paste-ups of the same ID.
  const cv::Mat patch = make_marker_bitmap(15, 120, 30);
  patch.copyTo(img(cv::Rect(40, 80, patch.cols, patch.rows)));
  patch.copyTo(img(cv::Rect(420, 200, patch.cols, patch.rows)));

  VmtProcessorConfig cfg = make_provisional_processor_config();
  cfg.marker_side_length = 0.25;
  VmtProcessor proc(cfg);
  FrameProcessResult fr;
  ASSERT_EQ(proc.process_frame(img, t0, calib, cam, fr), FrameStatus::Ok);
  EXPECT_GE(fr.decoded_count, 2);
  EXPECT_GE(fr.duplicate_identity_count, 2);
  EXPECT_EQ(fr.initialized_count, 0);
  EXPECT_FALSE(proc.tracks().has_track(id_of(15)));
  for (const auto & op : fr.observations) {
    if (op.identity.marker_id == 15) {
      EXPECT_EQ(
        op.pipeline_status, ObservationPipelineStatus::DuplicateIdentityInFrame);
    }
  }
}

TEST(VmtProcessor, G_PartialProcessingFailures)
{
  const CameraCalibration calib = make_calib();
  const double side = pasted_side_for_depth(800.0, 140.0, 1.8);
  const Timestamp t0 = seconds_to_timestamp(4.0);
  const CameraPose cam = make_cam_identity(t0);

  cv::Mat img(calib.image_height, calib.image_width, CV_8UC1, cv::Scalar(255));
  paste_marker(img, 17, 210, 130, 140);
  cv::rectangle(img, cv::Rect(10, 10, 20, 20), cv::Scalar(0), cv::FILLED);

  VmtProcessorConfig cfg = make_provisional_processor_config();
  cfg.marker_side_length = side;
  cfg.track_manager.candidate_selection.require_disambiguation_if_init_ambiguous =
    false;
  VmtProcessor proc(cfg);
  FrameProcessResult fr;
  ASSERT_EQ(proc.process_frame(img, t0, calib, cam, fr), FrameStatus::Ok);
  EXPECT_GE(fr.initialized_count, 1);
  EXPECT_TRUE(proc.tracks().has_track(id_of(17)));
}

TEST(VmtProcessor, H_InvalidFrameInputs)
{
  const CameraCalibration calib = make_calib();
  const Timestamp t0 = seconds_to_timestamp(1.0);
  CameraPose cam = make_cam_identity(t0);
  cv::Mat img(480, 640, CV_8UC1, cv::Scalar(220));

  VmtProcessorConfig cfg = make_provisional_processor_config();
  cfg.marker_side_length = pasted_side_for_depth(800.0, 140.0, 1.8);
  cfg.track_manager.candidate_selection.require_disambiguation_if_init_ambiguous =
    false;
  VmtProcessor proc(cfg);
  paste_marker(img, 19, 210, 130, 140);
  FrameProcessResult fr_ok;
  ASSERT_EQ(proc.process_frame(img, t0, calib, cam, fr_ok), FrameStatus::Ok);
  ASSERT_TRUE(proc.tracks().has_track(id_of(19)));
  const std::size_t n0 = proc.tracks().size();
  const int acc0 = proc.tracks().track(id_of(19))->accepted_observation_count;

  FrameProcessResult fr;
  CameraPose cam2 = make_cam_identity(seconds_to_timestamp(2));
  EXPECT_EQ(
    proc.process_frame(cv::Mat(), seconds_to_timestamp(2), calib, cam2, fr),
    FrameStatus::InvalidImage);
  EXPECT_EQ(proc.tracks().size(), n0);

  CameraCalibration bad = calib;
  bad.K(0, 0) = 0;
  EXPECT_EQ(
    proc.process_frame(img, seconds_to_timestamp(2), bad, cam2, fr),
    FrameStatus::InvalidCalibration);

  CameraPose cam_bad = cam2;
  cam_bad.q_MC = Quatd(0, 0, 0, 0);
  EXPECT_EQ(
    proc.process_frame(img, seconds_to_timestamp(2), calib, cam_bad, fr),
    FrameStatus::InvalidCameraPose);

  CameraPose cam_mis = cam2;
  cam_mis.stamp = seconds_to_timestamp(9);
  EXPECT_EQ(
    proc.process_frame(img, seconds_to_timestamp(2), calib, cam_mis, fr),
    FrameStatus::TimestampMismatch);

  EXPECT_EQ(proc.tracks().track(id_of(19))->accepted_observation_count, acc0);
}

TEST(VmtProcessor, I_RepeatedAndOutOfOrderFrames)
{
  const CameraCalibration calib = make_calib();
  const double side = pasted_side_for_depth(800.0, 140.0, 1.8);

  VmtProcessorConfig cfg = make_provisional_processor_config();
  cfg.marker_side_length = side;
  cfg.track_manager.candidate_selection.require_disambiguation_if_init_ambiguous =
    false;
  VmtProcessor proc(cfg);

  const Timestamp t0 = seconds_to_timestamp(10.0);
  CameraPose cam = make_cam_identity(t0);
  cv::Mat img(calib.image_height, calib.image_width, CV_8UC1, cv::Scalar(255));
  paste_marker(img, 23, 210, 130, 140);

  FrameProcessResult fr;
  ASSERT_EQ(proc.process_frame(img, t0, calib, cam, fr), FrameStatus::Ok);
  ASSERT_TRUE(proc.tracks().has_track(id_of(23)));
  const int acc = proc.tracks().track(id_of(23))->accepted_observation_count;

  EXPECT_EQ(proc.process_frame(img, t0, calib, cam, fr), FrameStatus::RepeatedFrameStamp);
  EXPECT_EQ(proc.tracks().track(id_of(23))->accepted_observation_count, acc);

  const Timestamp t_old = seconds_to_timestamp(9.0);
  CameraPose cam_old = make_cam_identity(t_old);
  EXPECT_EQ(
    proc.process_frame(img, t_old, calib, cam_old, fr),
    FrameStatus::OutOfOrderFrame);
  EXPECT_EQ(proc.tracks().track(id_of(23))->accepted_observation_count, acc);
}

TEST(VmtProcessor, J_RevisitProjection)
{
  const CameraCalibration calib = make_calib(
    640, 480, 800, {0.1, -0.05, 0.001, -0.002}, DistortionModel::PinholeRadTan);
  const double side = 0.4;
  const Timestamp t0 = seconds_to_timestamp(1.0);
  const Vec3d p_MA(0.1, -0.05, 1.8);
  const Quatd q_MA = quat_multiply(
    quat_from_axis_angle(Vec3d(0, 0, 1), 0.4),
    quat_from_axis_angle(Vec3d(1, 0, 0), 0.2));
  const CameraPose cam = make_cam_identity(t0);

  MarkerProjectionResult proj;
  ASSERT_EQ(
    vmt::project_marker_pose(
      id_of(1), t0, p_MA, q_MA, cam, calib, side, proj),
    ProjectionStatus::Ok);
  EXPECT_TRUE(proj.all_positive_depth);

  std::array<cv::Point2f, 4> gt;
  ASSERT_TRUE(project_marker_corners_gt(p_MA, q_MA, side, cam, calib, gt));
  for (int i = 0; i < 4; ++i) {
    EXPECT_NEAR(
      proj.corners_uv[static_cast<std::size_t>(i)].x, gt[static_cast<std::size_t>(i)].x,
      1e-4);
    EXPECT_NEAR(
      proj.corners_uv[static_cast<std::size_t>(i)].y, gt[static_cast<std::size_t>(i)].y,
      1e-4);
  }

  // Behind camera.
  CameraPose cam_behind = make_cam_identity(t0, Vec3d(0, 0, 3.5));
  MarkerProjectionResult behind;
  ASSERT_EQ(
    vmt::project_marker_pose(
      id_of(1), t0, p_MA, q_MA, cam_behind, calib, side, behind),
    ProjectionStatus::Ok);
  EXPECT_TRUE(behind.any_behind_camera);
  EXPECT_EQ(behind.fov, ProjectionFovStatus::BehindCamera);

  // Outside image (camera shifted far laterally).
  CameraPose cam_side = make_cam_identity(t0, Vec3d(3.0, 0.0, 0.0));
  MarkerProjectionResult outside;
  ASSERT_EQ(
    vmt::project_marker_pose(
      id_of(1), t0, p_MA, q_MA, cam_side, calib, side, outside),
    ProjectionStatus::Ok);
  if (!outside.any_behind_camera) {
    EXPECT_TRUE(
      outside.fov == ProjectionFovStatus::FullyOutside ||
      outside.fov == ProjectionFovStatus::PartiallyInside);
  }

  std::ofstream f(evidence_path("revisit_projection.csv"));
  f << "case,all_pos_depth,behind,fov\n";
  f << "nominal," << proj.all_positive_depth << "," << proj.any_behind_camera
    << "," << static_cast<int>(proj.fov) << "\n";
  f << "behind," << behind.all_positive_depth << "," << behind.any_behind_camera
    << "," << static_cast<int>(behind.fov) << "\n";
}

TEST(VmtProcessor, EndToEndSyntheticSequence)
{
  const CameraCalibration calib = make_calib(960, 720, 900);
  const double side = 0.30;
  struct Mk
  {
    int id;
    Vec3d p;
    Quatd q;
  };
  const std::vector<Mk> markers = {
    {4, Vec3d(-0.30, -0.15, 1.9), quat_identity()},
    {8, Vec3d(0.35, 0.10, 2.1),
      quat_from_axis_angle(Vec3d(0, 0, 1), 0.35)},
  };

  VmtProcessorConfig cfg = make_provisional_processor_config();
  cfg.marker_side_length = side;
  cfg.track_manager.candidate_selection.require_disambiguation_if_init_ambiguous =
    false;
  cfg.track_manager.confirmation.policy = vmt::ConfirmationPolicy::LegacyCount;
  cfg.track_manager.confirmation_accepted_count = 2;
  cfg.track_manager.candidate_selection.confirmation_accepted_count = 2;
  VmtProcessor proc(cfg);

  std::ofstream diag(evidence_path("frame_processing_diagnostics.csv"));
  diag << "k,decoded,usable,init,accepted,rejected,n_tracks\n";
  std::ofstream errs(evidence_path("multi_marker_track_results.csv"));
  errs << "k,id,pos_err,rot_err_deg,lifecycle\n";

  const std::vector<Vec3d> views = {
    Vec3d(0.0, 0.0, 0.0),
    Vec3d(0.08, 0.04, 0.0),
    Vec3d(-0.06, -0.05, 0.02),
    Vec3d(2.5, 0.0, 0.0),  // gap: markers leave FOV
    Vec3d(0.02, -0.01, 0.0),
  };

  for (std::size_t k = 0; k < views.size(); ++k) {
    const Timestamp tk = seconds_to_timestamp(0.4 * static_cast<double>(k));
    const CameraPose cam = make_cam_identity(tk, views[k]);
    cv::Mat img(calib.image_height, calib.image_width, CV_8UC1, cv::Scalar(220));
    for (const auto & m : markers) {
      render_marker(img, m.id, m.p, m.q, side, cam, calib);
    }
    FrameProcessResult fr;
    ASSERT_EQ(proc.process_frame(img, tk, calib, cam, fr), FrameStatus::Ok);
    diag << k << "," << fr.decoded_count << "," << fr.geometrically_usable_count
         << "," << fr.initialized_count << "," << fr.accepted_correction_count
         << "," << fr.rejected_observation_count << "," << proc.tracks().size()
         << "\n";

    for (const auto & m : markers) {
      if (!proc.tracks().has_track(id_of(m.id))) {
        continue;
      }
      const auto * tr = proc.tracks().track(id_of(m.id));
      errs << k << "," << m.id << "," << cv::norm(tr->ekf.state().p - m.p) << ","
           << quat_angle_deg(tr->ekf.state().q, m.q) << ","
           << static_cast<int>(tr->lifecycle) << "\n";
    }

    if (k == 0 || k == views.size() - 1) {
      cv::Mat bgr;
      cv::cvtColor(img, bgr, cv::COLOR_GRAY2BGR);
      vmt::draw_marker_observations(bgr, fr.detections);
      for (const auto & m : markers) {
        if (!proc.tracks().has_track(id_of(m.id))) {
          continue;
        }
        MarkerProjectionResult proj;
        if (proc.project_track(id_of(m.id), cam, calib, proj) ==
          ProjectionStatus::Ok)
        {
          vmt::draw_marker_projection(bgr, proj);
        }
      }
      cv::imwrite(
        evidence_path("e2e_frame_" + std::to_string(k) + ".png"), bgr);
    }
  }

  EXPECT_GE(proc.tracks().size(), 1u);
}

TEST(VmtProcessor, ConfirmationSemanticsRegression)
{
  // Narrow A6b fix: materially ambiguous accept ≠ disambiguation.
  using vmt::CandidateRankingMode;
  using vmt::MapMarkerMeasurement;
  using vmt::MarkerTrackManager;
  using vmt::ObservationProcessResult;
  using vmt::ObservationProcessStatus;
  using vmt::PoseCandidateSet;
  using vmt::TrackManagerConfig;

  auto make_P = [](const Quatd & q) {
    cv::Matx<double, 7, 7> P = cv::Matx<double, 7, 7>::zeros();
    for (int i = 0; i < 3; ++i) {
      P(i, i) = 0.01;
      P(3 + i, 3 + i) = 0.002;
    }
    (void)q;
    return P;
  };
  auto make_m = [&](int id, Timestamp stamp, const Vec3d & p, const Quatd & q,
                    double rmse) {
    MapMarkerMeasurement m;
    m.marker_id = id;
    m.stamp = stamp;
    m.p_MA = p;
    EXPECT_TRUE(vmt::quat_normalize(q, m.q_MA));
    m.pose_valid = true;
    m.covariance_valid = true;
    m.covariance = make_P(m.q_MA);
    m.reprojection_rmse = rmse;
    m.projected_size_px = 40.0;
    m.status = vmt::MapTransformStatus::Ok;
    return m;
  };

  TrackManagerConfig cfg;
  cfg.confirmation.policy = vmt::ConfirmationPolicy::LegacyCount;
  cfg.confirmation_accepted_count = 2;
  cfg.candidate_selection.confirmation_accepted_count = 2;
  cfg.candidate_selection.require_disambiguation_if_init_ambiguous = true;
  cfg.candidate_selection.enable_nis_gate = false;
  MarkerTrackManager mgr(cfg);

  const Timestamp t0 = seconds_to_timestamp(0.0);
  PoseCandidateSet set0;
  set0.identity = id_of(1);
  set0.stamp = t0;
  set0.candidates.push_back(
    {0, make_m(1, t0, Vec3d(1, 0, 0), quat_identity(), 0.2)});
  set0.candidates.push_back(
    {1, make_m(1, t0, Vec3d(2, 0, 0),
      quat_from_axis_angle(Vec3d(0, 0, 1), 1.5), 0.25)});
  ObservationProcessResult r0;
  ASSERT_EQ(mgr.process_observation(set0, r0), ObservationProcessStatus::Initialized);

  const Timestamp t1 = seconds_to_timestamp(0.1);
  ASSERT_EQ(mgr.predict(id_of(1), t1), vmt::TrackManagerStatus::Ok);
  PoseCandidateSet set1;
  set1.identity = id_of(1);
  set1.stamp = t1;
  set1.candidates.push_back(
    {0, make_m(1, t1, mgr.track(id_of(1))->ekf.state().p,
      mgr.track(id_of(1))->ekf.state().q, 0.1)});
  set1.candidates.push_back(
    {1, make_m(1, t1, Vec3d(5, 0, 0),
      quat_from_axis_angle(Vec3d(0, 0, 1), 2.0), 0.12)});
  ObservationProcessResult r1;
  ASSERT_EQ(mgr.process_observation(set1, r1), ObservationProcessStatus::Applied);
  ASSERT_TRUE(r1.ambiguity.materially_ambiguous);
  EXPECT_FALSE(mgr.track(id_of(1))->has_disambiguating_accept);
  EXPECT_EQ(mgr.track(id_of(1))->lifecycle, TrackLifecycle::Tentative);
}

namespace
{

// One image of an oblique marker, processed with the given supplied camera
// position error. The rendered view itself is always the true one.
struct NoiseRig
{
  CameraCalibration calib = make_calib(640, 480, 500);
  Vec3d p_MA{0.1, 0.05, 4.0};
  // Facing the camera (half turn about X), then tilted.
  Quatd q_MA = quat_multiply(
    quat_from_axis_angle(Vec3d(1, 0.4, 0.1), 0.6),
    quat_from_axis_angle(Vec3d(1, 0, 0), CV_PI));

  VmtProcessorConfig config(double xy, double z) const
  {
    VmtProcessorConfig cfg = make_provisional_processor_config();
    // The drawn 1.0 m patch has a 50 px quiet zone around a 200 px marker.
    cfg.marker_side_length = 2.0 / 3.0;
    cfg.additional_position_noise = {xy, z};
    return cfg;
  }

  FrameProcessResult step(
    VmtProcessor & proc, int k, const Vec3d & nav_error = Vec3d(0, 0, 0)) const
  {
    CameraPose cam = make_cam_identity(seconds_to_timestamp(1.0 + 0.032 * k));
    cv::Mat img(calib.image_height, calib.image_width, CV_8UC1, cv::Scalar(255));
    EXPECT_TRUE(render_marker(img, 7, p_MA, q_MA, 1.0, cam, calib));
    cam.p_MC += nav_error;
    FrameProcessResult fr;
    EXPECT_EQ(proc.process_frame(img, cam.stamp, calib, cam, fr), FrameStatus::Ok);
    EXPECT_EQ(fr.observations.size(), 1u);
    return fr;
  }
};

}  // namespace

TEST(VmtProcessor, AdditionalPositionNoiseReachesEveryStageOnce)
{
  const NoiseRig rig;
  const double add[3] = {0.25, 0.25, 0.09};
  VmtProcessor ref(rig.config(0, 0));
  VmtProcessor ctor(rig.config(0.5, 0.3));
  VmtProcessor setter;
  setter.set_config(rig.config(0.5, 0.3));

  // Initialization: P0 grows by the added variance, orientation is unchanged.
  rig.step(ref, 0);
  ASSERT_TRUE(ref.tracks().has_track(id_of(7)));
  for (VmtProcessor * proc : {&ctor, &setter}) {
    rig.step(*proc, 0);
    const auto & P = proc->tracks().track(id_of(7))->ekf.state().P;
    const auto & P0 = ref.tracks().track(id_of(7))->ekf.state().P;
    for (int i = 0; i < 7; ++i) {
      for (int j = 0; j < 7; ++j) {
        EXPECT_NEAR(P(i, j) - P0(i, j), i == j && i < 3 ? add[i] : 0.0, 1e-12);
      }
    }
  }
  const auto P0 = ctor.tracks().track(id_of(7))->ekf.state().P;

  // Evaluation: S = P + R for every candidate, so the term appears once from
  // the prior and once from the new measurement.
  const FrameProcessResult a = rig.step(ref, 1);
  const FrameProcessResult b = rig.step(ctor, 1);
  const auto & ra = a.observations[0].track_result.ranked;
  const auto & rb = b.observations[0].track_result.ranked;
  ASSERT_EQ(ra.size(), 2u);
  ASSERT_EQ(rb.size(), 2u);
  for (std::size_t c = 0; c < 2; ++c) {
    ASSERT_TRUE(ra[c].evaluated && rb[c].evaluated);
    for (int i = 0; i < 6; ++i) {
      for (int j = 0; j < 6; ++j) {
        EXPECT_NEAR(
          rb[c].evaluation.S(i, j) - ra[c].evaluation.S(i, j),
          i == j && i < 3 ? 2 * add[i] : 0.0, 1e-9);
      }
    }
  }

  // Correction: two equally uncertain measurements halve the variance.
  const auto & P1 = ctor.tracks().track(id_of(7))->ekf.state().P;
  for (int i = 0; i < 3; ++i) {
    EXPECT_NEAR(P1(i, i) / P0(i, i), 0.5, 0.02);
  }
}

TEST(VmtProcessor, AdditionalPositionNoiseInvalidConfigRejected)
{
  const NoiseRig rig;
  VmtProcessor proc(rig.config(-0.1, 0));
  cv::Mat img(480, 640, CV_8UC1, cv::Scalar(255));
  const CameraPose cam = make_cam_identity(seconds_to_timestamp(1.0));
  FrameProcessResult fr;
  EXPECT_EQ(
    proc.process_frame(img, cam.stamp, rig.calib, cam, fr),
    FrameStatus::InvalidConfig);
}

TEST(VmtProcessor, AdditionalPositionNoiseAllowsRecursionUnderNavigationError)
{
  const NoiseRig rig;
  const int kFrames = 60;
  struct Outcome {int corrections = 0; int recoveries = 0; double error = 0;};
  const auto run = [&](double xy) {
      VmtProcessor proc(rig.config(xy, 0));
      EXPECT_DOUBLE_EQ(
        proc.config().track_manager.candidate_selection.nis_threshold,
        vmt::kChi2_6_p99);
      std::mt19937 rng(7);
      std::normal_distribution<double> n(0.0, 0.5);
      Outcome o;
      for (int k = 0; k < kFrames; ++k) {
        const double ex = n(rng), ey = n(rng);
        const auto fr = rig.step(proc, k, Vec3d(ex, ey, 0));
        o.corrections += fr.accepted_correction_count - fr.initialized_count -
          fr.recovery_count;
        o.recoveries += fr.recovery_count;
      }
      if (!proc.tracks().has_track(id_of(7))) {
        ADD_FAILURE() << "marker not tracked";
        return o;
      }
      o.error = cv::norm(proc.tracks().track(id_of(7))->ekf.state().p - rig.p_MA);
      return o;
    };
  const Outcome without = run(0.0);
  const Outcome with = run(0.5);
  EXPECT_LT(without.corrections, kFrames / 3);
  EXPECT_GT(without.recoveries, kFrames / 4);
  EXPECT_GE(with.corrections, kFrames - 4);
  EXPECT_EQ(with.recoveries, 0);
  // Independent errors average out: 0.5 * sqrt(2 / 60) = 0.09 m expected.
  EXPECT_LT(with.error, 0.25);
}
