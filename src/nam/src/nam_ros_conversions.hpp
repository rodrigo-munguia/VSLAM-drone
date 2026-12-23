#ifndef NAM_ROS_CONVERSIONS_HPP
#define NAM_ROS_CONVERSIONS_HPP

// Pure ROS message → NAM measurement conversions (NAM-A2a.6c).
//
// No node state, no publishers: each helper takes a message plus the frozen
// NamConfig and NamRosAdapterConfig and returns a typed timestamped
// measurement or a rejection status. Rejections are counted by the node;
// nothing is clamped or repaired.
//
// Time: acquisition time = header.stamp as signed 64-bit nanoseconds
// (sec * 1e9 + nanosec). Callback arrival time is never used. Zero is a valid
// stamp. Stamps outside timestamp_in_domain() or with nanosec >= 1e9 are
// rejected.
//
// Observation identity: MeasurementIdentity{source_id, observation_id} with
// observation_id = static_cast<uint64_t>(stamp_ns). ASSUMPTION (documented):
// a source publishes at most one observation per header stamp, so
// (source, stamp) identifies one physical observation. Re-published messages
// with the same stamp are therefore treated as duplicates by the buffer.
//
// Covariance policy:
//   Configured (default): NamConfig Sigma_* → diagonal R, message covariance
//     ignored.
//   Message: use message covariance only when valid (finite, symmetric,
//     positive definite); otherwise fall back to configured R and flag
//     `message_covariance_fallback` in the result.
//
// Altitude: navigation Z only. mavros_msgs/Altitude.relative (when built with
// NAM_HAVE_MAVROS) or geometry_msgs/PointStamped.z on a dedicated topic. A
// rangefinder (bottom_clearance / terrain) is never used as navigation Z.

#include "nam_config.hpp"
#include "nam_ros_parameters.hpp"
#include "timestamped_navigation_measurements.hpp"

#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <sensor_msgs/msg/imu.hpp>

#ifdef NAM_HAVE_MAVROS
#include <mavros_msgs/msg/altitude.hpp>
#endif

#include <optional>
#include <string>

namespace nam
{

enum class ConversionStatus
{
  Ok = 0,
  InvalidStamp,
  FrameMismatch,
  OrientationUnavailable,  // Imu.orientation_covariance[0] == -1
  InvalidQuaternion,
  NonFinite
};

const char * to_string(ConversionStatus s);

struct ConversionResult
{
  ConversionStatus status = ConversionStatus::NonFinite;
  // Covariance bookkeeping (policy Message only).
  bool message_covariance_used = false;
  bool message_covariance_fallback = false;

  bool ok() const { return status == ConversionStatus::Ok; }
};

// --- Time -----------------------------------------------------------------

// sec * 1e9 + nanosec. nullopt if nanosec >= 1e9 or outside timestamp domain.
std::optional<Timestamp> stamp_from_ros(const builtin_interfaces::msg::Time & t);

// Inverse (floor division, so negative stamps round-trip). nullopt if the
// seconds part does not fit the int32 field of builtin_interfaces/Time or the
// stamp is outside the timestamp domain.
std::optional<builtin_interfaces::msg::Time> stamp_to_ros(Timestamp t);

// --- Frames / identity ----------------------------------------------------

// Empty frame is compatible when policy is AllowEmpty; otherwise exact match.
bool frame_matches(
  const std::string & actual, const std::string & expected, EmptyFramePolicy policy);

MeasurementIdentity make_identity(std::uint64_t source_id, Timestamp stamp);

// --- Covariance helpers ---------------------------------------------------

// Validates a row-major 3x3 block (finite, symmetric within tolerance,
// strictly positive definite) and returns a symmetrized copy.
bool valid_covariance3(const double * row_major_9, arma::mat::fixed<3, 3> & out);

// --- Measurement conversions ----------------------------------------------

// Imu.orientation (XYZW) → q_WB (WXYZ, normalized). Header frame = body frame.
// Rejects orientation_covariance[0] == -1 (orientation unavailable).
// Message policy: orientation_covariance is in ROS roll/pitch/yaw axes and is
// mapped to local right-composed angular R_theta via
// local_angular_covariance_from_ros_rpy(); fallback when pitch is near ±90°.
ConversionResult attitude_from_imu(
  const sensor_msgs::msg::Imu & msg,
  const NamConfig & config, const NamRosAdapterConfig & adapter,
  TimestampedAttitude & out);

// PointStamped (world frame): x,y used; z ignored. source = kSourcePositionXy.
ConversionResult position_xy_from_point(
  const geometry_msgs::msg::PointStamped & msg,
  const NamConfig & config, const NamRosAdapterConfig & adapter,
  TimestampedPositionXy & out);

// PointStamped (world frame): x,y,z. source = kSourcePositionXyz.
ConversionResult position_xyz_from_point(
  const geometry_msgs::msg::PointStamped & msg,
  const NamConfig & config, const NamRosAdapterConfig & adapter,
  TimestampedPositionXyz & out);

// Documented fallback: PointStamped.z in the world frame is navigation Z.
ConversionResult altitude_from_point(
  const geometry_msgs::msg::PointStamped & msg,
  const NamConfig & config, const NamRosAdapterConfig & adapter,
  TimestampedAltitude & out);

#ifdef NAM_HAVE_MAVROS
// mavros_msgs/Altitude.relative → p_W,z. Non-finite relative is rejected.
// Header frame is not checked (mavros does not publish a meaningful frame_id
// for this message); amsl / local / terrain / bottom_clearance are ignored.
ConversionResult altitude_from_mavros(
  const mavros_msgs::msg::Altitude & msg,
  const NamConfig & config, const NamRosAdapterConfig & adapter,
  TimestampedAltitude & out);
#endif

// TwistWithCovarianceStamped.twist.linear → v_W (world ENU). Header frame must
// equal world_frame_id (empty per policy). Angular part and the angular
// covariance block are unused. NOT a body-frame odometry twist.
ConversionResult velocity_world_from_twist(
  const geometry_msgs::msg::TwistWithCovarianceStamped & msg,
  const NamConfig & config, const NamRosAdapterConfig & adapter,
  TimestampedVelocityWorld & out);

}  // namespace nam

#endif  // NAM_ROS_CONVERSIONS_HPP
