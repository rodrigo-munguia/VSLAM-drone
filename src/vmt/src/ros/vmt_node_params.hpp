#ifndef VMT_NODE_PARAMS_HPP
#define VMT_NODE_PARAMS_HPP

// Declared ROS parameters for vmt_node (VMT-IMPL-A7a / A7b).

#include "ros/detection_reporting.hpp"
#include "ros/pending_image_queue.hpp"
#include "ros/split_position_matcher.hpp"
#include "ros/vmt_ros_conversions.hpp"
#include "ros/vmt_visualization.hpp"
#include "nav_buffer.hpp"
#include "vmt_processor.hpp"

#include <rclcpp/rclcpp.hpp>

#include <string>

namespace vmt
{

enum class PositionInputMode
{
  CompleteXyz = 0,
  SplitXyZ = 1,
};

enum class ExtrinsicsSource
{
  TfStatic = 0,
  Configured = 1,
};

enum class NavigationReferenceOriginPolicy
{
  // Verified payload: XY and absolute Z share Webots/odom ENU origin.
  ConsistentEnuWorld = 0,
  // Apply explicit Z offset (map_z = alt_z - offset). Offset must be configured.
  ExplicitVerticalOffset = 1,
};

struct VmtNodeParams
{
  // Topics
  std::string attitude_topic = "/payload/imu";
  std::string position_xyz_topic = "/payload/external_position_xyz";
  std::string position_xy_topic = "/payload/external_position_xy";
  std::string altitude_topic = "/payload/navigation_altitude";
  std::string image_topic = "/payload/image";
  std::string camera_info_topic = "/payload/camera_info";

  PositionInputMode position_input_mode = PositionInputMode::SplitXyZ;

  // Frames
  RosAdapterFrameConfig frames;
  std::string tf_body_frame = "payload_ahrs";
  std::string tf_optical_frame = "payload_camera_optical";

  ExtrinsicsSource extrinsics_source = ExtrinsicsSource::TfStatic;
  // Configured T_BC fallback / explicit (slam-default camera vs AHRS).
  double extrinsics_p_bc_x = 0.1;
  double extrinsics_p_bc_y = 0.0;
  double extrinsics_p_bc_z = 0.0;
  // Scalar-first qw,qx,qy,qz — optical→body from slam-default XYZW.
  double extrinsics_q_bc_w = 0.0;
  double extrinsics_q_bc_x = 0.7071067811865476;
  double extrinsics_q_bc_y = -0.7071067811865476;
  double extrinsics_q_bc_z = 0.0;

  NavigationReferenceOriginPolicy nav_reference_origin_policy =
    NavigationReferenceOriginPolicy::ConsistentEnuWorld;
  double vertical_reference_offset_m = 0.0;

  NavBufferConfig nav_buffer;
  PendingImageQueueConfig pending_queue;
  SplitPositionMatcherConfig split_matcher;

  int sensor_qos_depth = 64;
  int status_log_period_ms = 5000;

  // Processing control (A7c). false: wait for a /vmt/track_markers goal.
  bool auto_start = true;
  // Republication rate of retained estimates while processing is stopped.
  double idle_detection_publish_rate_hz = 2.0;

  // Processor / marker (PROVISIONAL — uncalibrated operational).
  double marker_side_length_m = 1.0;
  int aruco_dictionary_id = 0;  // cv::aruco::DICT_4X4_50
  // "adaptive_subpix", "subpix" (historical fixed 5 px half-window) or "none".
  ArucoCornerRefine aruco_corner_refine = ArucoCornerRefine::AdaptiveSubpix;
  double aruco_adaptive_window_beta = 0.40;
  int aruco_adaptive_window_min = 2;
  int aruco_adaptive_window_max = 5;
  bool enable_nis_gate = true;
  double nis_threshold = 16.812;

  // Additional map-frame position measurement std dev (A8c2). 0 = visual only.
  AdditionalPositionNoise additional_position_noise;

  // Confirmation (A8b5b1). "evidence" (production) or "legacy_count".
  ConfirmationConfig confirmation;

  // Tentative unsupported-age expiration (A8b5a). Default off = historical.
  bool tentative_expiration_enabled = false;
  double tentative_max_unsupported_age_s = 5.0;

  // --- Reporting / diagnostics (A7b) ---
  bool detections_enable = true;
  std::string detections_topic = "/vmt/detections";
  bool detections_include_tentative = false;
  std::string detections_frame_id = "odom";
  double detections_bbox_thickness_m = 0.0;  // planar; not in EKF model
  std::string detections_class_id_4x4_50 = "aruco_4x4_50";

  bool image_tracks_enable = true;
  std::string image_tracks_topic = "/vmt/image_tracks";
  bool image_tracks_require_subscriber = true;

  bool markers_enable = true;
  std::string markers_topic = "/vmt/markers";
  bool markers_require_subscriber = true;
  double markers_covariance_sigma_scale = 1.0;
  bool markers_draw_covariance = true;
  bool markers_draw_orientation_uncertainty = false;
  double markers_orientation_uncertainty_max_rad = 0.7853981633974483;
  double markers_outline_line_width_m = 0.02;

  bool frame_diagnostics_enable = false;
  std::string frame_diagnostics_topic = "/vmt/frame_diagnostics";
};

DetectionReportingConfig detection_config_from_params(const VmtNodeParams & p);
VisualizationConfig visualization_config_from_params(const VmtNodeParams & p);

const char * to_string(PositionInputMode mode);
const char * to_string(ExtrinsicsSource source);
const char * to_string(NavigationReferenceOriginPolicy policy);

VmtNodeParams declare_and_load_params(rclcpp::Node & node);

CameraExtrinsics configured_extrinsics(const VmtNodeParams & p);

VmtProcessorConfig processor_config_from_params(const VmtNodeParams & p);

}  // namespace vmt

#endif  // VMT_NODE_PARAMS_HPP
