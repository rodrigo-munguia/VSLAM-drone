#ifndef VMT_DETECTION_REPORTING_HPP
#define VMT_DETECTION_REPORTING_HPP

// vision_msgs Detection3D reporting from MarkerTrack (VMT-IMPL-A7b).
// Outside vmt_core. No action / class filtering.

#include "marker_track.hpp"
#include "ros/pose_covariance_ros.hpp"

#include <builtin_interfaces/msg/time.hpp>
#include <vision_msgs/msg/detection3_d.hpp>
#include <vision_msgs/msg/detection3_d_array.hpp>

#include <string>
#include <vector>

namespace vmt
{

// Provisional placeholder — NOT a calibrated detection probability.
constexpr double kDetectionConfidencePlaceholder = 1.0;
constexpr double kTentativeConfidencePlaceholder = 0.5;

struct DetectionReportingConfig
{
  std::string output_frame_id = "odom";
  double marker_side_length_m = 1.0;
  // BoundingBox3D z size: 0 = planar (estimation). Nonzero = viz-only thickness
  // for consumers that reject zero extent (not used in the EKF model).
  double bbox_thickness_m = 0.0;
  bool include_tentative = false;
  // class_id for DICT_4X4_50; other dictionaries use aruco_dict_<id>.
  std::string class_id_4x4_50 = "aruco_4x4_50";
};

// Stable Detection3D.id from MarkerIdentity (physical identity).
std::string detection_id_string(const MarkerIdentity & identity);

// Provisional mission class string (technology/dictionary), not marker_id.
std::string provisional_class_id(
  const MarkerIdentity & identity,
  const DetectionReportingConfig & config);

builtin_interfaces::msg::Time stamp_to_ros(Timestamp stamp_ns);

bool track_to_detection3d(
  const MarkerTrack & track,
  const DetectionReportingConfig & config,
  Timestamp reporting_stamp_ns,
  vision_msgs::msg::Detection3D & out,
  std::string * message = nullptr);

// Accumulated tracks → Detection3DArray.
// array.header.stamp = reporting snapshot; each detection.header.stamp =
// last_accepted_stamp (observation freshness). Does not mutate tracks/EKF.
vision_msgs::msg::Detection3DArray tracks_to_detection_array(
  const std::vector<const MarkerTrack *> & tracks,
  const DetectionReportingConfig & config,
  Timestamp reporting_stamp_ns);

}  // namespace vmt

#endif  // VMT_DETECTION_REPORTING_HPP
