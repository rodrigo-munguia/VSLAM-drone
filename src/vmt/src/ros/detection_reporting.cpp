#include "ros/detection_reporting.hpp"

#include "quat_math.hpp"

#include <opencv2/aruco.hpp>

#include <cmath>
#include <cstdint>
#include <sstream>

namespace vmt
{
namespace
{

constexpr std::int64_t kNsPerSec = 1000000000LL;

}  // namespace

std::string detection_id_string(const MarkerIdentity & identity)
{
  // Stable across messages: technology + dictionary + decoded id.
  std::ostringstream oss;
  if (identity.dictionary_id == cv::aruco::DICT_4X4_50) {
    oss << "aruco_4x4_50/" << identity.marker_id;
  } else {
    oss << "aruco_dict_" << identity.dictionary_id << "/" << identity.marker_id;
  }
  return oss.str();
}

std::string provisional_class_id(
  const MarkerIdentity & identity,
  const DetectionReportingConfig & config)
{
  // Class = marker technology/dictionary family — NOT the decoded marker ID.
  // Production DetectObjects class namespace remains Open (UAV Accelerator).
  if (identity.dictionary_id == cv::aruco::DICT_4X4_50) {
    return config.class_id_4x4_50;
  }
  std::ostringstream oss;
  oss << "aruco_dict_" << identity.dictionary_id;
  return oss.str();
}

builtin_interfaces::msg::Time stamp_to_ros(Timestamp stamp_ns)
{
  builtin_interfaces::msg::Time t;
  t.sec = static_cast<std::int32_t>(stamp_ns / kNsPerSec);
  t.nanosec = static_cast<std::uint32_t>(
    stamp_ns - static_cast<Timestamp>(t.sec) * kNsPerSec);
  if (stamp_ns < 0 && t.nanosec != 0) {
    // Normalize negative remainders.
    --t.sec;
    t.nanosec = static_cast<std::uint32_t>(
      static_cast<Timestamp>(t.nanosec) + kNsPerSec);
  }
  return t;
}

bool track_to_detection3d(
  const MarkerTrack & track,
  const DetectionReportingConfig & config,
  Timestamp reporting_stamp_ns,
  vision_msgs::msg::Detection3D & out,
  std::string * message)
{
  out = vision_msgs::msg::Detection3D{};
  if (!track.identity.valid() || !track.ekf.initialized()) {
    if (message) {
      *message = "track not initialized";
    }
    return false;
  }
  if (track.lifecycle == TrackLifecycle::Tentative && !config.include_tentative) {
    if (message) {
      *message = "tentative excluded";
    }
    return false;
  }

  const auto & st = track.ekf.state();
  Quatd qn;
  if (!quat_normalize(st.q, qn)) {
    if (message) {
      *message = "invalid track quaternion";
    }
    return false;
  }
  PoseCovarianceRosResult cov;
  if (!pose_covariance_7_to_ros6(qn, st.P, cov)) {
    if (message) {
      *message = "covariance conversion failed: " + cov.message;
    }
    return false;
  }

  // Per-detection header: last accepted visual observation (freshness).
  // Falls back to estimator state stamp if never accepted (should not happen
  // for confirmed tracks).
  const Timestamp obs_stamp =
    (track.last_accepted_stamp != 0) ? track.last_accepted_stamp : st.stamp;
  out.header.stamp = stamp_to_ros(obs_stamp);
  out.header.frame_id = config.output_frame_id;
  out.id = detection_id_string(track.identity);

  vision_msgs::msg::ObjectHypothesisWithPose hyp;
  hyp.hypothesis.class_id = provisional_class_id(track.identity, config);
  // PLACEHOLDER — not calibrated probability (see design / A7b report).
  hyp.hypothesis.score =
    (track.lifecycle == TrackLifecycle::Confirmed) ?
    kDetectionConfidencePlaceholder : kTentativeConfidencePlaceholder;

  hyp.pose.pose.position.x = st.p[0];
  hyp.pose.pose.position.y = st.p[1];
  hyp.pose.pose.position.z = st.p[2];
  // ROS XYZW from scalar-first.
  hyp.pose.pose.orientation.w = qn[0];
  hyp.pose.pose.orientation.x = qn[1];
  hyp.pose.pose.orientation.y = qn[2];
  hyp.pose.pose.orientation.z = qn[3];
  for (std::size_t i = 0; i < 36; ++i) {
    hyp.pose.covariance[i] = cov.covariance[i];
  }
  out.results.push_back(hyp);

  out.bbox.center = hyp.pose.pose;
  out.bbox.size.x = config.marker_side_length_m;
  out.bbox.size.y = config.marker_side_length_m;
  out.bbox.size.z = config.bbox_thickness_m;  // 0 = planar; not in EKF model

  (void)reporting_stamp_ns;
  if (message) {
    *message = "ok";
  }
  return true;
}

vision_msgs::msg::Detection3DArray tracks_to_detection_array(
  const std::vector<const MarkerTrack *> & tracks,
  const DetectionReportingConfig & config,
  Timestamp reporting_stamp_ns)
{
  vision_msgs::msg::Detection3DArray arr;
  arr.header.stamp = stamp_to_ros(reporting_stamp_ns);
  arr.header.frame_id = config.output_frame_id;
  for (const MarkerTrack * t : tracks) {
    if (t == nullptr) {
      continue;
    }
    vision_msgs::msg::Detection3D det;
    if (track_to_detection3d(*t, config, reporting_stamp_ns, det, nullptr)) {
      arr.detections.push_back(std::move(det));
    }
  }
  return arr;
}

}  // namespace vmt
