#ifndef NAM_ROS_PARAMETERS_HPP
#define NAM_ROS_PARAMETERS_HPP

// ROS 2 parameter loading for the NAM adapter (NAM-A2a.6c).
//
// Two parameter groups are declared on the node:
//   1. Operational NAM math/lifecycle keys (Pascal_Snake, identical to
//      config/nam_params.yaml). Typed defaults come from
//      NamConfig::ShippedDefaults(). Invalid values are REJECTED (no silent
//      clamp): load_nam_config_from_node() returns false with an error string.
//   2. ROS adapter keys (frames, topics, covariance / frame policies).
//
// Parameters are read once at construction. Runtime changes are rejected by
// the guard installed with install_nam_parameter_immutability_guard(): the
// estimator is constructed from the frozen config, so a live update would
// silently diverge from what is running. `use_sim_time` is never guarded.
//
// nam_core stays ROS-free; this file is part of the nam_ros library only.

#include "nam_config.hpp"

#include <rclcpp/rclcpp.hpp>

#include <string>
#include <vector>

namespace nam
{

// How the adapter obtains measurement covariance.
//   Configured: always use NamConfig Sigma_* defaults (shipped default).
//   Message:    use message covariance when present AND valid (finite,
//               symmetric, positive definite); otherwise fall back to the
//               configured default (counted by the node).
enum class CovariancePolicy
{
  Configured = 0,
  Message
};

// Empty header.frame_id handling.
//   AllowEmpty: empty frame is compatible with the configured frame.
//   RejectEmpty: empty frame is a mismatch.
enum class EmptyFramePolicy
{
  AllowEmpty = 0,
  RejectEmpty
};

// Altitude source selection (navigation Z; never a rangefinder).
//   MavrosRelative: mavros_msgs/Altitude.relative on Altitude_topic
//                   (only available when built with NAM_HAVE_MAVROS).
//   PointStamped:   geometry_msgs/PointStamped.z on Altitude_point_topic
//                   (documented fallback).
// Parameter Altitude_source accepts "auto" (build default), "mavros_relative",
// "point_stamped".
enum class AltitudeSource
{
  MavrosRelative = 0,
  PointStamped
};

// Measurement source ids for MeasurementIdentity (stable, documented).
constexpr std::uint64_t kSourceAttitude = 1;
constexpr std::uint64_t kSourcePositionXy = 2;
constexpr std::uint64_t kSourceAltitude = 3;
constexpr std::uint64_t kSourceVelocityWorld = 4;
constexpr std::uint64_t kSourcePositionXyz = 5;

struct NamRosAdapterConfig
{
  // World / navigation frame: "map" or "odom". Body frame: FLU base_link.
  std::string world_frame_id = "odom";
  std::string body_frame_id = "base_link";

  // Input topics (match the standalone Webots / LocalSLAM publishers).
  std::string attitude_topic = "/payload/imu";                   // sensor_msgs/Imu
  std::string position_xy_topic = "/EKFslam/external_position_xy";   // PointStamped
  std::string position_xyz_topic = "/EKFslam/external_position_xyz"; // PointStamped
  std::string altitude_topic = "/EKFslam/altitude";              // mavros_msgs/Altitude
  std::string altitude_point_topic = "/EKFslam/navigation_altitude";  // PointStamped
  std::string velocity_world_topic = "/nam/velocity_world";  // TwistWithCovarianceStamped

  // Outputs / services.
  std::string odometry_topic = "/nam/odometry";
  // Plot2 Path / PointCloud2 (NAM-A5-VIS). Empty → do not publish.
  std::string path_topic = "/nam/path";
  std::string landmarks_topic = "/nam/landmarks";
  int path_max_poses = 10000;
  std::string lifecycle_state_topic = "/nam/lifecycle_state";  // std_msgs/UInt8
  std::string enable_service = "/nam/enable";                  // std_srvs/SetBool
  // NAM-A3.7 diagnostic: inject controlled Cartesian map (Trigger).
  std::string diagnostic_inject_service = "/nam/diagnostic_inject_map";

  AltitudeSource altitude_source = AltitudeSource::PointStamped;
  CovariancePolicy covariance_policy = CovariancePolicy::Configured;
  EmptyFramePolicy empty_frame_policy = EmptyFramePolicy::AllowEmpty;

  // Subscription queue depth for sensor topics (SensorDataQoS, keep_last).
  int sensor_queue_depth = 100;

  // --- Visual front-end ingestion (NAM-A3.1b); does not touch the EKF ---
  // Shipped default false: navigation-only until explicitly enabled.
  bool visual_frontend_enable = false;
  std::string cam_image_topic = "/payload/image";
  std::string cam_info_topic = "/payload/camera_info";
  // "raw" | "rectified" — must not be inferred from coefficients alone.
  std::string camera_image_domain = "raw";
  // Empty = accept any frame_id from CameraInfo; else must match.
  std::string expected_camera_frame = "payload_camera_optical";
  bool diagnostic_image_enable = false;
  std::string diagnostic_image_topic = "/nam/diagnostic_image";
  // When true, diagnostic image includes exclusion-mask tints (A3.3).
  bool feature_diagnostic_masks_enable = true;
  // CameraInfo QoS: reliable keep_last (latched-style publishers).
  int camera_info_queue_depth = 5;
  // CSV file appended with one row per landmark birth (NAM-QA-A1). Empty: use
  // the NAM_QA_A1_BIRTH_LOG environment variable; off when that is unset too.
  std::string landmark_init_birth_log;

  static NamRosAdapterConfig ShippedDefaults();

  bool is_valid(std::string * error = nullptr) const;
};

// Declares (if needed) and reads adapter parameters. On any invalid value
// returns false and sets `error`; `out` is left unchanged on failure.
bool load_nam_ros_adapter_config_from_node(
  rclcpp::Node & node, NamRosAdapterConfig & out, std::string & error);

// 1. Start from NamConfig::ShippedDefaults()
// 2. declare_parameter for EVERY operational key (typed defaults)
// 3. get_parameter into a candidate NamConfig
// 4. validate_nam_config(); failure → false + error (no clamp)
// Also declares the ROS adapter parameters so they are visible/overridable.
// `out` is assigned only on success.
bool load_nam_config_from_node(
  rclcpp::Node & node, NamConfig & out, std::string & error);

// Names of every operational + adapter parameter (immutable after load).
std::vector<std::string> nam_immutable_parameter_names();

// Rejects set-parameter requests that touch any NAM key. Other parameters
// (e.g. use_sim_time) pass through. Keep the returned handle alive.
rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
install_nam_parameter_immutability_guard(rclcpp::Node & node);

// String converters (exposed for tests / logging).
const char * to_string(CovariancePolicy p);
const char * to_string(EmptyFramePolicy p);
const char * to_string(AltitudeSource s);

}  // namespace nam

#endif  // NAM_ROS_PARAMETERS_HPP
