#ifndef VMT_NODE_HPP
#define VMT_NODE_HPP

// Operational ROS 2 VMT node (VMT-IMPL-A7a / A7b / A7c).
// Sensor ingest + Detection3DArray / diagnostic visualization.
// Algorithms remain in vmt_core. The TrackMarkers action only starts and stops
// image processing; detections are reported on the detection topic.
//
// Threading: everything that touches estimator or processing state, including
// the /clock jump callback, runs in the node's default (mutually exclusive)
// callback group. Only abort_goal() may run on another thread
// (context shutdown); goal_mutex_ protects the goal for that case.

#include "ros/detection_reporting.hpp"
#include "ros/pending_image_queue.hpp"
#include "ros/split_position_matcher.hpp"
#include "ros/vmt_node_params.hpp"
#include "ros/vmt_ros_conversions.hpp"
#include "ros/vmt_visualization.hpp"
#include "camera_pose_query.hpp"
#include "vmt_processor.hpp"

#include <vmt/action/track_markers.hpp>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <vision_msgs/msg/detection3_d_array.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace vmt
{

struct VmtNodeDiagnostics
{
  std::uint64_t images_received = 0;
  std::uint64_t images_rejected_conversion = 0;
  std::uint64_t images_ignored_stopped = 0;
  std::uint64_t images_before_restart = 0;
  std::uint64_t camera_info_received = 0;
  std::uint64_t camera_info_rejected = 0;
  std::uint64_t calibration_valid = 0;
  std::uint64_t attitude_received = 0;
  std::uint64_t attitude_rejected = 0;
  std::uint64_t attitude_inserted = 0;
  std::uint64_t position_complete_received = 0;
  std::uint64_t position_complete_rejected = 0;
  std::uint64_t position_xy_received = 0;
  std::uint64_t altitude_received = 0;
  std::uint64_t position_composed = 0;
  std::uint64_t position_inserted = 0;
  std::uint64_t unmatched_xy_z = 0;
  std::uint64_t extrinsics_ok = 0;
  std::uint64_t extrinsics_fail = 0;
  std::uint64_t nav_interp_failures = 0;
  std::uint64_t decoded_markers = 0;
  std::uint64_t tracks_maintained_peak = 0;
  std::uint64_t clock_resets = 0;
  std::uint64_t stale_pre_reset_rejected = 0;
  std::uint64_t detections_published = 0;
  std::uint64_t image_tracks_published = 0;
  std::uint64_t markers_published = 0;
  std::uint64_t frame_diagnostics_published = 0;
};

class VmtNode : public rclcpp::Node
{
public:
  using TrackMarkers = action::TrackMarkers;
  using GoalHandle = rclcpp_action::ServerGoalHandle<TrackMarkers>;

  explicit VmtNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~VmtNode() override;

  bool is_running() const { return running_; }
  std::size_t pending_images() const { return pending_.size(); }

  const VmtNodeDiagnostics & diagnostics() const { return diag_; }
  const PendingImageDiagnostics & pending_diagnostics() const
  {
    return pending_.diagnostics();
  }
  const VmtProcessor & processor() const { return processor_; }
  bool has_valid_calibration() const { return calibration_ready_; }
  bool has_valid_extrinsics() const { return extrinsics_ready_; }

  // Exposed for focused tests.
  void handle_attitude_for_test(const sensor_msgs::msg::Imu & msg);
  void handle_position_xyz_for_test(const geometry_msgs::msg::PointStamped & msg);
  void handle_position_xy_for_test(const geometry_msgs::msg::PointStamped & msg);
  void handle_altitude_for_test(const geometry_msgs::msg::PointStamped & msg);
  void handle_image_for_test(const sensor_msgs::msg::Image & msg);
  void handle_camera_info_for_test(const sensor_msgs::msg::CameraInfo & msg);
  void set_extrinsics_for_test(const CameraExtrinsics & ext);
  void drain_for_test();
  vision_msgs::msg::Detection3DArray build_detections_for_test(
    Timestamp reporting_stamp) const;
  visualization_msgs::msg::MarkerArray build_markers_for_test(
    Timestamp stamp) const;
  void publish_reset_outputs_for_test();
  // Test / jump-callback entry: genuine ROS simulation-clock rewind only.
  void handle_clock_jump_for_test(std::int64_t delta_ns);

private:
  void attitude_callback(const sensor_msgs::msg::Imu::SharedPtr msg);
  void position_xyz_callback(const geometry_msgs::msg::PointStamped::SharedPtr msg);
  void position_xy_callback(const geometry_msgs::msg::PointStamped::SharedPtr msg);
  void altitude_callback(const geometry_msgs::msg::PointStamped::SharedPtr msg);
  void image_callback(const sensor_msgs::msg::Image::SharedPtr msg);
  void camera_info_callback(const sensor_msgs::msg::CameraInfo::SharedPtr msg);

  void insert_attitude(const TimestampedAttitude & a);
  void insert_position(const TimestampedPosition & p);
  void try_resolve_extrinsics();
  void on_ros_clock_jump(const rcl_time_jump_t & jump);
  void perform_simulation_reset(std::int64_t delta_ns);
  // Reject acquisition stamps from a previous sim epoch after a genuine reset.
  bool accept_measurement_stamp(Timestamp stamp);
  void drain_pending();
  std::optional<Timestamp> newest_nav_stamp() const;
  void status_timer_callback();

  // Processing control (A7c).
  void start_processing(const char * reason);
  void stop_processing(const char * reason, PendingDropReason drop);
  Timestamp restart_boundary() const;
  rclcpp_action::GoalResponse handle_goal();
  rclcpp_action::CancelResponse handle_cancel();
  void handle_accepted(const std::shared_ptr<GoalHandle> & goal);
  void finish_cancel();
  // Ownership of the active goal: whoever takes it sends the terminal state.
  std::shared_ptr<GoalHandle> take_goal();
  bool has_goal() const;
  void abort_goal(const char * reason);
  void idle_publish_callback();

  std::vector<const MarkerTrack *> collect_tracks() const;
  void publish_after_frame(
    const PendingImage & pending,
    const CameraPose & camera,
    const FrameProcessResult & frame);
  void publish_reset_outputs(Timestamp stamp);

  VmtNodeParams params_;
  DetectionReportingConfig detection_cfg_;
  VisualizationConfig viz_cfg_;
  CameraPoseQuery pose_query_;
  VmtProcessor processor_;
  PendingImageQueue pending_;
  SplitPositionMatcher split_matcher_;

  CameraCalibration calibration_;
  bool calibration_ready_ = false;
  bool calibration_compatible_ = true;
  bool extrinsics_ready_ = false;

  Timestamp last_reset_report_stamp_ns_ = 0;

  bool running_ = false;
  // Images acquired at or before this stamp belong to a stopped interval.
  std::optional<Timestamp> restart_boundary_ns_;
  std::optional<Timestamp> newest_ignored_image_ns_;
  mutable std::mutex goal_mutex_;
  std::shared_ptr<GoalHandle> active_goal_;
  VmtNodeDiagnostics diag_;

  rclcpp::JumpHandler::SharedPtr clock_jump_handler_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr attitude_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr position_xyz_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr position_xy_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr altitude_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;

  rclcpp::Publisher<vision_msgs::msg::Detection3DArray>::SharedPtr detections_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_tracks_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr frame_diagnostics_pub_;

  rclcpp::TimerBase::SharedPtr status_timer_;
  rclcpp::TimerBase::SharedPtr extrinsics_timer_;
  rclcpp::TimerBase::SharedPtr idle_publish_timer_;
  rclcpp::TimerBase::SharedPtr cancel_timer_;
  rclcpp_action::Server<TrackMarkers>::SharedPtr action_server_;
  std::optional<rclcpp::PreShutdownCallbackHandle> pre_shutdown_handle_;
};

}  // namespace vmt

#endif  // VMT_NODE_HPP
