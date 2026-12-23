#ifndef VMT_ROS_CONVERSIONS_HPP
#define VMT_ROS_CONVERSIONS_HPP

// ROS ↔ VMT adapters (VMT-IMPL-A7a). No vehicle navigation estimation.
// Attitude: orientation-only sensor_msgs/Imu (AHRS). Position: PointStamped.
// Images: mono8 / bgr8 / rgb8. CameraInfo → CameraCalibration (pinhole).

#include "camera_calibration.hpp"
#include "camera_extrinsics.hpp"
#include "nav_types.hpp"

#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/transform.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include <opencv2/core.hpp>

#include <optional>
#include <string>

namespace vmt
{

enum class RosConversionStatus
{
  Ok = 0,
  InvalidStamp,
  FrameMismatch,
  OrientationUnavailable,
  InvalidQuaternion,
  NonFinite,
  UnsupportedEncoding,
  UnsupportedDistortion,
  InvalidIntrinsics,
  SizeMismatch,
  EmptyImage,
};

const char * to_string(RosConversionStatus status);

enum class EmptyFramePolicy
{
  Allow = 0,
  Reject = 1,
};

struct RosAdapterFrameConfig
{
  std::string expected_body_frame = "payload_ahrs";
  std::string expected_map_frame = "odom";
  std::string expected_optical_frame = "payload_camera_optical";
  EmptyFramePolicy empty_frame_policy = EmptyFramePolicy::Allow;
};

struct RosConversionResult
{
  RosConversionStatus status = RosConversionStatus::Ok;
  bool ok() const { return status == RosConversionStatus::Ok; }
};

std::optional<Timestamp> stamp_from_ros(const builtin_interfaces::msg::Time & t);

bool frame_matches(
  const std::string & actual,
  const std::string & expected,
  EmptyFramePolicy policy);

// ROS XYZW → VMT scalar-first [qw,qx,qy,qz], normalized.
bool quat_from_ros_xyzw(
  double x, double y, double z, double w, Quatd & q_out);

RosConversionResult attitude_from_imu(
  const sensor_msgs::msg::Imu & msg,
  const RosAdapterFrameConfig & frames,
  TimestampedAttitude & out);

RosConversionResult position_xyz_from_point(
  const geometry_msgs::msg::PointStamped & msg,
  const RosAdapterFrameConfig & frames,
  TimestampedPosition & out,
  double vertical_reference_offset_m = 0.0);

// XY only (z ignored). frame = map.
RosConversionResult position_xy_from_point(
  const geometry_msgs::msg::PointStamped & msg,
  const RosAdapterFrameConfig & frames,
  Timestamp & stamp_out,
  double & x_out,
  double & y_out);

// Altitude only (absolute ENU Z from point.z).
RosConversionResult altitude_from_point(
  const geometry_msgs::msg::PointStamped & msg,
  const RosAdapterFrameConfig & frames,
  Timestamp & stamp_out,
  double & z_out);

// Converts to CV_8UC1 (mono8) or CV_8UC3 BGR. Preserves acquisition stamp.
RosConversionResult image_from_msg(
  const sensor_msgs::msg::Image & msg,
  const RosAdapterFrameConfig & frames,
  cv::Mat & image_out,
  Timestamp & stamp_out);

RosConversionResult camera_info_from_msg(
  const sensor_msgs::msg::CameraInfo & msg,
  const RosAdapterFrameConfig & frames,
  CameraCalibration & calib_out,
  Timestamp & stamp_out);

// TF transform: translation + XYZW rotation → CameraExtrinsics (T_BC).
// Interprets transform as mapping source(optical) → target(body).
RosConversionResult extrinsics_from_transform(
  const geometry_msgs::msg::Transform & tf,
  CameraExtrinsics & out);

bool calibrations_compatible(
  const CameraCalibration & a,
  const CameraCalibration & b,
  double eps = 1e-9);

}  // namespace vmt

#endif  // VMT_ROS_CONVERSIONS_HPP
