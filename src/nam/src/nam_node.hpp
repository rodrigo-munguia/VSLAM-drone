#ifndef NAM_NODE_HPP
#define NAM_NODE_HPP

// ROS 2 adapter node around NavigationLifecycle (NAM-A2a.6c).
//
// Threading: designed for a SINGLE-THREADED executor. Every subscription and
// the enable service share one MutuallyExclusive callback group, so
// NavigationLifecycle (not thread-safe) is only touched serially even if the
// node is added to a MultiThreadedExecutor. The only cross-thread entry is the
// ROS clock jump callback, which touches an atomic fault flag only.
//
// Time: acquisition time = message header.stamp. Watermark is
// acquisition-driven (NavigationMeasurementBuffer advances from admitted
// stamps); there is NO clock-driven timer and NO flush on activation.
// use_sim_time works through the standard ROS parameter; a backward clock
// jump latches a fault flag and all further sensor input is rejected with a
// warning (no automatic recovery / reset in this slice).
//
// Outputs:
//   odometry_topic       nav_msgs/Odometry  — only when initialized, once per
//                        submit/activation that committed a state change.
//   lifecycle_state_topic std_msgs/UInt8     — 0 Collecting, 1 ActivationPending,
//                        2 Initialized (transient-local, published on change).
// Service:
//   enable_service       std_srvs/SetBool — true: request_activation();
//                        false: unsupported (NAM has no disable/reset here).

#include "camera_info_adapter.hpp"
#include "camera_model.hpp"
#include "camera_pose_history.hpp"
#include "landmark_init_orchestrator.hpp"
#include "map_management.hpp"
#include "nam_config.hpp"
#include "navigation_lifecycle.hpp"
#include "progressive_init.hpp"
#include "nam_ros_conversions.hpp"
#include "nam_ros_output.hpp"
#include "nam_ros_parameters.hpp"
#include "visual/camera_frame.hpp"
#include "visual/pending_frame_store.hpp"
#include "visual/visual_frontend.hpp"

#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include <unordered_set>
#include <std_srvs/srv/trigger.hpp>

#ifdef NAM_HAVE_MAVROS
#include <mavros_msgs/msg/altitude.hpp>
#endif

#include <atomic>
#include <cstdint>
#include <fstream>
#include <memory>
#include <optional>

namespace nam
{

// Per-modality input accounting. Every received message ends in exactly one
// of: conversion reject, clock-fault reject, buffer reject, or submitted.
struct ModalityCounters
{
  std::uint64_t received = 0;
  std::uint64_t submitted = 0;
  // Conversion rejections.
  std::uint64_t invalid_stamp = 0;
  std::uint64_t frame_mismatch = 0;
  std::uint64_t orientation_unavailable = 0;
  std::uint64_t invalid_quaternion = 0;
  std::uint64_t non_finite = 0;
  // Policy bookkeeping.
  std::uint64_t message_covariance_used = 0;
  std::uint64_t message_covariance_fallback = 0;
  // Rejections after conversion.
  std::uint64_t clock_fault_rejected = 0;
  std::uint64_t buffer_duplicate = 0;
  std::uint64_t buffer_late = 0;
  std::uint64_t buffer_overflow = 0;
  std::uint64_t buffer_other = 0;

  std::uint64_t conversion_rejected() const
  {
    return invalid_stamp + frame_mismatch + orientation_unavailable +
           invalid_quaternion + non_finite;
  }
  std::uint64_t buffer_rejected() const
  {
    return buffer_duplicate + buffer_late + buffer_overflow + buffer_other;
  }
};

struct VisualIngestCounters
{
  std::uint64_t images_received = 0;
  std::uint64_t images_accepted = 0;
  std::uint64_t images_rejected = 0;
  std::uint64_t images_before_calibration = 0;
  std::uint64_t unsupported_encoding = 0;
  std::uint64_t invalid_stamp = 0;
  std::uint64_t duplicate_stamp = 0;
  std::uint64_t out_of_order_stamp = 0;
  std::uint64_t calibration_mismatch = 0;
  std::uint64_t camera_info_received = 0;
  std::uint64_t camera_info_accepted = 0;
  std::uint64_t camera_info_rejected = 0;
  std::uint64_t camera_info_identical = 0;
  int last_width = 0;
  int last_height = 0;
  Timestamp first_accepted_stamp = 0;
  Timestamp latest_accepted_stamp = 0;
  bool have_first_accepted = false;
};

struct NamRosCounters
{
  ModalityCounters attitude;
  ModalityCounters position_xy;
  ModalityCounters position_xyz;
  ModalityCounters altitude;
  ModalityCounters velocity;
  VisualIngestCounters visual;
  std::uint64_t camera_priors_ok = 0;
  std::uint64_t camera_priors_rejected = 0;
  std::uint64_t camera_events_admitted = 0;
  std::uint64_t map_aware_frames_processed = 0;
  std::uint64_t pending_frame_overflow = 0;
  std::uint64_t pending_frame_expired = 0;
  std::uint64_t duplicate_frame_skips = 0;
  std::uint64_t odometry_published = 0;
  std::uint64_t odometry_conversion_failures = 0;
  std::uint64_t enable_requests = 0;
  std::uint64_t unsupported_disable_requests = 0;

  std::uint64_t total_conversion_rejected() const
  {
    return attitude.conversion_rejected() + position_xy.conversion_rejected() +
           position_xyz.conversion_rejected() + altitude.conversion_rejected() +
           velocity.conversion_rejected();
  }
};

class NamNode : public rclcpp::Node
{
public:
  // Throws std::runtime_error if parameters are invalid (no clamping).
  explicit NamNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  const NamConfig & config() const { return config_; }
  const NamRosAdapterConfig & adapter_config() const { return adapter_; }
  const NavigationLifecycle & lifecycle() const { return *lifecycle_; }
  const NamRosCounters & counters() const { return counters_; }

  // Bounded map management (NAM-A5); empty / zero while disabled.
  const LandmarkManagementTable & landmark_management_table() const
  {
    return landmark_table_;
  }
  const MapManagementDiagnostics & map_management_diagnostics() const
  {
    return map_management_diag_;
  }

  bool clock_fault() const { return clock_fault_.load(); }

  // Clock-jump handler (invoked by the ROS clock; public for tests). Any
  // backward jump latches the fault flag.
  void on_clock_jump(const rcl_time_jump_t & jump);

  // Message entry points (public so tests may drive the node deterministically
  // without DDS). They are the same functions the subscriptions call.
  void handle_imu(const sensor_msgs::msg::Imu & msg);
  void handle_position_xy(const geometry_msgs::msg::PointStamped & msg);
  void handle_position_xyz(const geometry_msgs::msg::PointStamped & msg);
  void handle_altitude_point(const geometry_msgs::msg::PointStamped & msg);
#ifdef NAM_HAVE_MAVROS
  void handle_altitude_mavros(const mavros_msgs::msg::Altitude & msg);
#endif
  void handle_velocity_world(
    const geometry_msgs::msg::TwistWithCovarianceStamped & msg);
  void handle_camera_info(const sensor_msgs::msg::CameraInfo & msg);
  void handle_image(const sensor_msgs::msg::Image & msg);

  // Visual ingest accessors (tests). Never touches NavigationLifecycle.
  const CalibrationLifecycle & calibration_lifecycle() const { return cal_life_; }
  const visual::BoundedFrameStore & frame_store() const { return frames_store_; }
  const visual::VisualFrontend & visual_frontend() const { return visual_fe_; }
  visual::VisualFrontend & visual_frontend() { return visual_fe_; }
  const visual::FrontendProcessResult & last_frontend_result() const
  {
    return last_fe_result_;
  }
  const std::optional<CameraPriorResult> & last_camera_prior() const
  {
    return lifecycle_->last_camera_prior();
  }

  // Test/diagnostic activation entry (same path as /nam/enable true).
  LifecycleActivationResult request_activation_for_test()
  {
    return lifecycle_->request_activation();
  }

  // Optional exclusion inputs for the next process_frame (tests / future ROS).
  void set_mapped_exclusion_for_test(const visual::ExclusionMask & m)
  {
    mapped_excl_ = m;
  }
  void set_target_exclusion_for_test(const visual::ExclusionMask & m)
  {
    target_excl_ = m;
  }

private:
  void create_interfaces();

  void note_conversion(const ConversionResult & r, ModalityCounters & c);
  void submit_observation(
    const TimestampedNavigationMeasurement & m, ModalityCounters & c);
  void after_committed_change();
  void publish_lifecycle_state_if_changed(bool force = false);
  void publish_odometry_if_changed();
  std::uint64_t accepted_revision() const;
  void maybe_publish_diagnostic_image(const visual::CameraFrame & frame);

  void on_enable(
    const std_srvs::srv::SetBool::Request::SharedPtr request,
    std_srvs::srv::SetBool::Response::SharedPtr response);
  void on_diagnostic_inject(
    const std_srvs::srv::Trigger::Request::SharedPtr request,
    std_srvs::srv::Trigger::Response::SharedPtr response);

  NamConfig config_;
  NamRosAdapterConfig adapter_;
  NamOutputFrames frames_;
  std::unique_ptr<NavigationLifecycle> lifecycle_;
  NamRosCounters counters_;

  // Visual front end (A3.1b–A3.4b): calibration + frames + map-aware tracking.
  CalibrationLifecycle cal_life_;
  visual::BoundedFrameStore frames_store_;
  visual::PendingFrameStore pending_frames_;
  visual::CameraFrame last_processed_frame_;
  bool have_last_processed_frame_ = false;
  visual::VisualFrontend visual_fe_;
  visual::FrontendProcessResult last_fe_result_;
  visual::ExclusionMask mapped_excl_;
  visual::ExclusionMask target_excl_;
  CameraExtrinsics payload_extrinsics_;
  CameraImageDomain cam_domain_ = CameraImageDomain::Raw;
  std::uint64_t image_sequence_ = 0;
  bool have_last_image_stamp_ = false;
  Timestamp last_image_stamp_ = 0;

  void process_released_camera_priors(
    const std::vector<CameraPriorResult> & priors);

  // Cycle hooks (Alt B): FE after temporary prior; package VisualFrame obs.
  void on_cycle_camera_prior(const CameraPriorResult & prior);
  bool fill_visual_frame_observations(
    Timestamp acquisition_stamp,
    std::uint64_t frame_sequence,
    VisualFrameObservations & out);

  static void on_cycle_camera_prior_thunk(
    void * ctx, const CameraPriorResult & prior);
  static bool fill_visual_frame_observations_thunk(
    void * ctx,
    Timestamp acquisition_stamp,
    std::uint64_t frame_sequence,
    VisualFrameObservations & out);

  // Last packaged observations keyed by camera sequence (cycle VisualFrame).
  VisualFrameObservations last_visual_frame_obs_;
  bool have_last_visual_frame_obs_ = false;

  // NAM-A4 autonomous initialization.
  CameraPoseHistory camera_pose_history_;
  LandmarkId next_landmark_id_{1};
  LandmarkInitDiagnostics landmark_init_diag_{};
  // NAM-QA-A1 progressive initialization + optional birth CSV.
  ProgressiveInitBank progressive_init_bank_;
  std::ofstream birth_log_;
  void open_birth_log();
  void log_births(const std::vector<LandmarkBirthTelemetry> & births);
  void on_after_visual_frame(
    Timestamp acquisition_stamp, std::uint64_t frame_sequence);
  static void on_after_visual_frame_thunk(
    void * ctx, Timestamp acquisition_stamp, std::uint64_t frame_sequence);

  // NAM-A5 bounded map management. The table capacity is Max_landmarks.
  MapManagementConfig map_management_cfg_{};
  LandmarkManagementTable landmark_table_{};
  MapManagementDiagnostics map_management_diag_{};
  static void on_visual_correction_result_thunk(
    void * ctx, const VisualFrameObservations & frame,
    const VisualFrameCorrectionResult & result);

  std::atomic<bool> clock_fault_{false};
  rclcpp::JumpHandler::SharedPtr jump_handler_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_guard_;

  rclcpp::CallbackGroup::SharedPtr callback_group_;

  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr sub_xy_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr sub_xyz_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr sub_alt_point_;
#ifdef NAM_HAVE_MAVROS
  rclcpp::Subscription<mavros_msgs::msg::Altitude>::SharedPtr sub_alt_mavros_;
#endif
  rclcpp::Subscription<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr
    sub_vel_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr sub_cam_info_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_image_;

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_path_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_landmarks_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr pub_state_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_diag_image_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr srv_enable_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_diagnostic_inject_;
  bool diagnostic_inject_done_ = false;

  nav_msgs::msg::Path path_msg_;
  // LandmarkIds promoted in the last few visual frames (cyan overlay).
  std::unordered_set<LandmarkId> recent_birth_ids_;
  int recent_birth_ttl_frames_ = 0;

  bool have_published_odom_ = false;
  Timestamp last_pub_estimator_stamp_ = 0;
  std::uint64_t last_pub_revision_ = 0;
  bool have_published_state_ = false;
  std::uint8_t last_pub_state_ = 0;

  void publish_path_and_landmarks(const nav_msgs::msg::Odometry & odom);
};

}  // namespace nam

#endif  // NAM_NODE_HPP
