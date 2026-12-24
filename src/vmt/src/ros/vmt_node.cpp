#include "ros/vmt_node.hpp"

#include "ros/frame_diagnostics_reporting.hpp"

#include <tf2/exceptions.h>

#include <chrono>
#include <cmath>
#include <utility>

namespace vmt
{
namespace
{

rclcpp::QoS payload_sensor_qos(int depth)
{
  // Matches slam-payload-ros-v1: reliable, volatile, KeepLast(64).
  return rclcpp::QoS(rclcpp::KeepLast(static_cast<size_t>(std::max(1, depth))))
    .reliable()
    .durability_volatile();
}

constexpr char kTrackMarkersAction[] = "/vmt/track_markers";

// With use_sim_time, rclcpp would run /clock (and so the reset callback) on its
// own thread, racing with image processing. Keep it on the node's executor.
rclcpp::NodeOptions single_threaded_clock(rclcpp::NodeOptions options)
{
  return options.use_clock_thread(false);
}

}  // namespace

VmtNode::VmtNode(const rclcpp::NodeOptions & options)
: Node("vmt_node", single_threaded_clock(options)),
  params_(declare_and_load_params(*this)),
  detection_cfg_(detection_config_from_params(params_)),
  viz_cfg_(visualization_config_from_params(params_)),
  pose_query_(params_.nav_buffer, configured_extrinsics(params_)),
  processor_(processor_config_from_params(params_)),
  pending_(params_.pending_queue),
  split_matcher_(params_.split_matcher)
{
  if (params_.extrinsics_source == ExtrinsicsSource::Configured) {
    CameraExtrinsics ext = configured_extrinsics(params_);
    std::string err;
    if (validate_camera_extrinsics(ext, &err)) {
      pose_query_.set_extrinsics(ext);
      extrinsics_ready_ = true;
      ++diag_.extrinsics_ok;
    } else {
      RCLCPP_ERROR(get_logger(), "Invalid configured extrinsics: %s", err.c_str());
      ++diag_.extrinsics_fail;
    }
  } else {
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    extrinsics_timer_ = create_wall_timer(
      std::chrono::milliseconds(200),
      [this]() { try_resolve_extrinsics(); });
  }

  const auto qos = payload_sensor_qos(params_.sensor_qos_depth);

  attitude_sub_ = create_subscription<sensor_msgs::msg::Imu>(
    params_.attitude_topic, qos,
    [this](const sensor_msgs::msg::Imu::SharedPtr msg) {
      attitude_callback(msg);
    });

  if (params_.position_input_mode == PositionInputMode::CompleteXyz) {
    position_xyz_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
      params_.position_xyz_topic, qos,
      [this](const geometry_msgs::msg::PointStamped::SharedPtr msg) {
        position_xyz_callback(msg);
      });
  } else {
    position_xy_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
      params_.position_xy_topic, qos,
      [this](const geometry_msgs::msg::PointStamped::SharedPtr msg) {
        position_xy_callback(msg);
      });
    altitude_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
      params_.altitude_topic, qos,
      [this](const geometry_msgs::msg::PointStamped::SharedPtr msg) {
        altitude_callback(msg);
      });
  }

  image_sub_ = create_subscription<sensor_msgs::msg::Image>(
    params_.image_topic, qos,
    [this](const sensor_msgs::msg::Image::SharedPtr msg) {
      image_callback(msg);
    });

  camera_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
    params_.camera_info_topic, qos,
    [this](const sensor_msgs::msg::CameraInfo::SharedPtr msg) {
      camera_info_callback(msg);
    });

  const auto out_qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable();
  if (params_.detections_enable) {
    detections_pub_ =
      create_publisher<vision_msgs::msg::Detection3DArray>(
        params_.detections_topic, out_qos);
  }
  if (params_.image_tracks_enable) {
    image_tracks_pub_ =
      create_publisher<sensor_msgs::msg::Image>(
        params_.image_tracks_topic, out_qos);
  }
  if (params_.markers_enable) {
    markers_pub_ =
      create_publisher<visualization_msgs::msg::MarkerArray>(
        params_.markers_topic, out_qos);
  }
  if (params_.frame_diagnostics_enable) {
    frame_diagnostics_pub_ = create_publisher<std_msgs::msg::String>(
      params_.frame_diagnostics_topic, out_qos);
  }

  status_timer_ = create_wall_timer(
    std::chrono::milliseconds(std::max(500, params_.status_log_period_ms)),
    [this]() { status_timer_callback(); });

  // Genuine simulation rewind only (ROS /clock). Sensor acquisition stamps must
  // not share a global watermark — delayed images vs faster AHRS caused A8b's
  // false estimator resets (from_stamp % 8ms AHRS, to_stamp % 32ms camera).
  rcl_jump_threshold_t jump_threshold{};
  jump_threshold.on_clock_change = false;
  jump_threshold.min_forward.nanoseconds = 0;       // disabled
  jump_threshold.min_backward.nanoseconds = -1;     // any backward /clock jump
  clock_jump_handler_ = get_clock()->create_jump_callback(
    nullptr,
    [this](const rcl_time_jump_t & jump) { on_ros_clock_jump(jump); },
    jump_threshold);

  RCLCPP_INFO(
    get_logger(),
    "vmt_node ready: attitude=%s position_mode=%s image=%s body=%s optical=%s "
    "extrinsics=%s nav_origin=%s detections=%s image_tracks=%s markers=%s "
    "additional_position_noise_xy=%.3f m z=%.3f m sim_reset=ros_clock_jump",
    params_.attitude_topic.c_str(),
    to_string(params_.position_input_mode),
    params_.image_topic.c_str(),
    params_.frames.expected_body_frame.c_str(),
    params_.frames.expected_optical_frame.c_str(),
    to_string(params_.extrinsics_source),
    to_string(params_.nav_reference_origin_policy),
    params_.detections_enable ? params_.detections_topic.c_str() : "off",
    params_.image_tracks_enable ? params_.image_tracks_topic.c_str() : "off",
    params_.markers_enable ? params_.markers_topic.c_str() : "off",
    params_.additional_position_noise.xy_m,
    params_.additional_position_noise.z_m);

  idle_publish_timer_ = create_wall_timer(
    std::chrono::duration<double>(1.0 / params_.idle_detection_publish_rate_hz),
    [this]() { idle_publish_callback(); });
  cancel_timer_ = create_wall_timer(
    std::chrono::milliseconds(1), [this]() { finish_cancel(); });
  cancel_timer_->cancel();

  if (params_.auto_start) {
    running_ = true;  // no restart boundary: historical continuous operation
    RCLCPP_INFO(get_logger(), "processing RUNNING: automatic startup");
  } else {
    RCLCPP_INFO(
      get_logger(), "processing STOPPED: waiting for a goal on %s",
      kTrackMarkersAction);
  }
  action_server_ = rclcpp_action::create_server<TrackMarkers>(
    this, kTrackMarkersAction,
    [this](const rclcpp_action::GoalUUID &, TrackMarkers::Goal::ConstSharedPtr) {
      return handle_goal();
    },
    [this](const std::shared_ptr<GoalHandle>) { return handle_cancel(); },
    [this](const std::shared_ptr<GoalHandle> goal) { handle_accepted(goal); });
  // Runs before the context closes, so the client still receives the result.
  pre_shutdown_handle_ =
    get_node_base_interface()->get_context()->add_pre_shutdown_callback(
    [this]() { abort_goal("node shutdown"); });
}

VmtNode::~VmtNode()
{
  get_node_base_interface()->get_context()->remove_pre_shutdown_callback(
    *pre_shutdown_handle_);
  abort_goal("node shutdown");
}

// ---------------------------------------------------------------------------
// Processing control (A7c)
// ---------------------------------------------------------------------------
void VmtNode::start_processing(const char * reason)
{
  restart_boundary_ns_ = restart_boundary();
  newest_ignored_image_ns_.reset();
  running_ = true;
  RCLCPP_INFO(
    get_logger(),
    "processing RUNNING: %s; tracks=%zu images_after=%.3f s processed=%lu",
    reason, processor_.tracks().size(),
    static_cast<double>(*restart_boundary_ns_) * 1e-9,
    static_cast<unsigned long>(pending_.diagnostics().processed));
}

void VmtNode::stop_processing(const char * reason, PendingDropReason drop)
{
  if (!running_) {
    return;
  }
  running_ = false;
  const std::size_t dropped = pending_.size();
  pending_.clear(drop);
  RCLCPP_INFO(
    get_logger(),
    "processing STOPPED: %s; at=%.3f s tracks=%zu pending_dropped=%zu "
    "processed=%lu",
    reason, static_cast<double>(get_clock()->now().nanoseconds()) * 1e-9,
    processor_.tracks().size(), dropped,
    static_cast<unsigned long>(pending_.diagnostics().processed));
}

// Latest known time at the moment of restarting. ROS time normally decides; the
// newest sensor stamps cover a /clock that lags them.
Timestamp VmtNode::restart_boundary() const
{
  const Timestamp now =
    static_cast<Timestamp>(get_clock()->now().nanoseconds());
  std::optional<Timestamp> sensor = newest_nav_stamp();
  if (newest_ignored_image_ns_ &&
    (!sensor || *newest_ignored_image_ns_ > *sensor))
  {
    sensor = newest_ignored_image_ns_;
  }
  if (!sensor) {
    return now;
  }
  // Sensors on an unrelated clock (e.g. use_sim_time not set): comparing with
  // ROS time would reject every future image.
  constexpr Timestamp kUnrelatedClockNs = 3600LL * 1000000000LL;
  if (now - *sensor > kUnrelatedClockNs) {
    RCLCPP_WARN(
      get_logger(),
      "sensor stamps are far behind ROS time; using them as restart boundary "
      "(check use_sim_time)");
    return *sensor;
  }
  return std::max(now, *sensor);
}

rclcpp_action::GoalResponse VmtNode::handle_goal()
{
  if (has_goal()) {
    RCLCPP_WARN(get_logger(), "goal rejected: another goal is active");
    return rclcpp_action::GoalResponse::REJECT;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

void VmtNode::handle_accepted(const std::shared_ptr<GoalHandle> & goal)
{
  {
    std::lock_guard<std::mutex> lock(goal_mutex_);
    active_goal_ = goal;
  }
  if (running_) {
    RCLCPP_INFO(
      get_logger(),
      "goal accepted: acquired control of running processing; tracks=%zu",
      processor_.tracks().size());
  } else {
    start_processing("goal accepted");
  }
}

rclcpp_action::CancelResponse VmtNode::handle_cancel()
{
  stop_processing("goal cancellation", PendingDropReason::ProcessingStopped);
  // The goal enters CANCELING only after this callback returns, so the
  // terminal state is sent from a one-shot timer.
  cancel_timer_->reset();
  return rclcpp_action::CancelResponse::ACCEPT;
}

void VmtNode::finish_cancel()
{
  {
    std::lock_guard<std::mutex> lock(goal_mutex_);
    if (active_goal_ && active_goal_->is_active() &&
      !active_goal_->is_canceling())
    {
      return;  // transition not visible yet; try again on the next tick
    }
  }
  cancel_timer_->cancel();
  const auto goal = take_goal();
  if (!goal) {
    return;
  }
  auto result = std::make_shared<TrackMarkers::Result>();
  result->success = true;
  try {
    goal->canceled(result);
    RCLCPP_INFO(get_logger(), "goal canceled");
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "goal cancel failed: %s", e.what());
  }
}

std::shared_ptr<VmtNode::GoalHandle> VmtNode::take_goal()
{
  std::lock_guard<std::mutex> lock(goal_mutex_);
  return std::exchange(active_goal_, nullptr);
}

bool VmtNode::has_goal() const
{
  std::lock_guard<std::mutex> lock(goal_mutex_);
  return active_goal_ != nullptr;
}

void VmtNode::abort_goal(const char * reason)
{
  const auto goal = take_goal();
  if (!goal) {
    return;
  }
  auto result = std::make_shared<TrackMarkers::Result>();
  result->success = false;
  try {
    goal->abort(result);
    RCLCPP_WARN(get_logger(), "goal aborted: %s", reason);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "goal abort failed: %s", e.what());
  }
}

void VmtNode::idle_publish_callback()
{
  if (running_ || !detections_pub_) {
    return;  // frame-driven publication applies while running
  }
  detections_pub_->publish(
    tracks_to_detection_array(
      collect_tracks(), detection_cfg_,
      static_cast<Timestamp>(get_clock()->now().nanoseconds())));
  ++diag_.detections_published;
}

void VmtNode::handle_attitude_for_test(const sensor_msgs::msg::Imu & msg)
{
  attitude_callback(std::make_shared<sensor_msgs::msg::Imu>(msg));
}

void VmtNode::handle_position_xyz_for_test(
  const geometry_msgs::msg::PointStamped & msg)
{
  position_xyz_callback(
    std::make_shared<geometry_msgs::msg::PointStamped>(msg));
}

void VmtNode::handle_position_xy_for_test(
  const geometry_msgs::msg::PointStamped & msg)
{
  position_xy_callback(
    std::make_shared<geometry_msgs::msg::PointStamped>(msg));
}

void VmtNode::handle_altitude_for_test(
  const geometry_msgs::msg::PointStamped & msg)
{
  altitude_callback(std::make_shared<geometry_msgs::msg::PointStamped>(msg));
}

void VmtNode::handle_image_for_test(const sensor_msgs::msg::Image & msg)
{
  image_callback(std::make_shared<sensor_msgs::msg::Image>(msg));
}

void VmtNode::handle_camera_info_for_test(
  const sensor_msgs::msg::CameraInfo & msg)
{
  camera_info_callback(std::make_shared<sensor_msgs::msg::CameraInfo>(msg));
}

void VmtNode::set_extrinsics_for_test(const CameraExtrinsics & ext)
{
  pose_query_.set_extrinsics(ext);
  extrinsics_ready_ = true;
  ++diag_.extrinsics_ok;
}

void VmtNode::drain_for_test()
{
  drain_pending();
}

vision_msgs::msg::Detection3DArray VmtNode::build_detections_for_test(
  Timestamp reporting_stamp) const
{
  return tracks_to_detection_array(
    collect_tracks(), detection_cfg_, reporting_stamp);
}

visualization_msgs::msg::MarkerArray VmtNode::build_markers_for_test(
  Timestamp stamp) const
{
  return tracks_to_marker_array(collect_tracks(), viz_cfg_, stamp);
}

void VmtNode::publish_reset_outputs_for_test()
{
  publish_reset_outputs(last_reset_report_stamp_ns_);
}

void VmtNode::handle_clock_jump_for_test(std::int64_t delta_ns)
{
  rcl_time_jump_t jump{};
  jump.clock_change = RCL_ROS_TIME_NO_CHANGE;
  jump.delta.nanoseconds = delta_ns;
  on_ros_clock_jump(jump);
}

std::vector<const MarkerTrack *> VmtNode::collect_tracks() const
{
  std::vector<const MarkerTrack *> out;
  for (const auto & id : processor_.tracks().identities()) {
    const MarkerTrack * t = processor_.tracks().track(id);
    if (t != nullptr) {
      out.push_back(t);
    }
  }
  return out;
}

void VmtNode::publish_reset_outputs(Timestamp stamp)
{
  if (detections_pub_) {
    vision_msgs::msg::Detection3DArray empty;
    empty.header.stamp = stamp_to_ros(stamp);
    empty.header.frame_id = detection_cfg_.output_frame_id;
    detections_pub_->publish(empty);
    ++diag_.detections_published;
  }
  if (markers_pub_) {
    markers_pub_->publish(
      marker_array_delete_all(viz_cfg_.output_frame_id, stamp));
    ++diag_.markers_published;
  }
}

void VmtNode::publish_after_frame(
  const PendingImage & pending,
  const CameraPose & camera,
  const FrameProcessResult & frame)
{
  const auto tracks = collect_tracks();

  if (detections_pub_) {
    auto arr = tracks_to_detection_array(
      tracks, detection_cfg_, pending.stamp);
    detections_pub_->publish(arr);
    ++diag_.detections_published;
  }

  if (image_tracks_pub_) {
    const bool want =
      !params_.image_tracks_require_subscriber ||
      image_tracks_pub_->get_subscription_count() > 0;
    if (want) {
      cv::Mat bgr;
      if (build_annotated_image(
          pending.image, frame, processor_, camera, calibration_, viz_cfg_,
          bgr))
      {
        image_tracks_pub_->publish(
          annotated_image_to_msg(
            bgr, pending.stamp, viz_cfg_.optical_frame_id));
        ++diag_.image_tracks_published;
      }
    }
  }

  if (markers_pub_) {
    const bool want =
      !params_.markers_require_subscriber ||
      markers_pub_->get_subscription_count() > 0;
    if (want) {
      if (!frame.expired_tracks.empty()) {
        std::vector<MarkerIdentity> expired_ids;
        expired_ids.reserve(frame.expired_tracks.size());
        for (const ExpiredTrackInfo & e : frame.expired_tracks) {
          expired_ids.push_back(e.identity);
        }
        markers_pub_->publish(
          tracks_to_marker_deletes(expired_ids, viz_cfg_, pending.stamp));
        ++diag_.markers_published;
      }
      markers_pub_->publish(
        tracks_to_marker_array(tracks, viz_cfg_, pending.stamp));
      ++diag_.markers_published;
    }
  }

  if (frame_diagnostics_pub_) {
    std_msgs::msg::String msg;
    msg.data = build_frame_diagnostics_json(
      frame, diag_.clock_resets, &processor_.tracks());
    frame_diagnostics_pub_->publish(msg);
    ++diag_.frame_diagnostics_published;
  }
}

void VmtNode::try_resolve_extrinsics()
{
  if (extrinsics_ready_ || !tf_buffer_) {
    return;
  }
  try {
    // lookupTransform(target, source): maps source → target = T_BC
    // (optical → body FLU).
    const auto tf = tf_buffer_->lookupTransform(
      params_.tf_body_frame, params_.tf_optical_frame, tf2::TimePointZero);
    CameraExtrinsics ext;
    const auto r = extrinsics_from_transform(tf.transform, ext);
    if (!r.ok()) {
      ++diag_.extrinsics_fail;
      return;
    }
    pose_query_.set_extrinsics(ext);
    extrinsics_ready_ = true;
    ++diag_.extrinsics_ok;
    RCLCPP_INFO(
      get_logger(),
      "Resolved T_BC from TF %s ← %s  p=[%.3f,%.3f,%.3f]",
      params_.tf_body_frame.c_str(), params_.tf_optical_frame.c_str(),
      ext.p_BC[0], ext.p_BC[1], ext.p_BC[2]);
    if (extrinsics_timer_) {
      extrinsics_timer_->cancel();
    }
    drain_pending();
  } catch (const tf2::TransformException &) {
    // Keep retrying.
  }
}

void VmtNode::on_ros_clock_jump(const rcl_time_jump_t & jump)
{
  if (jump.delta.nanoseconds >= 0) {
    return;
  }
  perform_simulation_reset(jump.delta.nanoseconds);
}

void VmtNode::perform_simulation_reset(std::int64_t delta_ns)
{
  ++diag_.clock_resets;
  const Timestamp now_ns = static_cast<Timestamp>(get_clock()->now().nanoseconds());
  last_reset_report_stamp_ns_ = now_ns;

  RCLCPP_WARN(
    get_logger(),
    "ROS simulation-clock backward jump (delta=%.3f s); clearing nav/pending/"
    "tracks",
    static_cast<double>(delta_ns) * 1e-9);

  pending_.clear(PendingDropReason::ClockReset);
  pose_query_.navigation().positions().clear();
  pose_query_.navigation().attitudes().clear();
  processor_.reset();
  split_matcher_.clear();
  // Boundaries from the previous epoch no longer apply.
  restart_boundary_ns_.reset();
  newest_ignored_image_ns_.reset();
  publish_reset_outputs(now_ns);
  // A goal owns tracking that no longer exists: stop and abort it. Without a
  // goal the current state is kept (automatic operation continues).
  if (has_goal()) {
    stop_processing("simulation-clock reset", PendingDropReason::ClockReset);
    abort_goal("simulation-clock reset");
  }
}

bool VmtNode::accept_measurement_stamp(Timestamp stamp)
{
  // Only after a genuine /clock rewind: delayed previous-epoch leftovers still
  // carry large acquisition stamps (≫ post-jump ROS time). Ordinary delayed
  // images are behind ROS time and are always accepted (no sensor watermark).
  if (diag_.clock_resets == 0) {
    return true;
  }
  const Timestamp now_ns =
    static_cast<Timestamp>(get_clock()->now().nanoseconds());
  constexpr Timestamp kMaxFutureSkewNs = 2000000000LL;  // 2 s
  if (stamp > now_ns + kMaxFutureSkewNs) {
    ++diag_.stale_pre_reset_rejected;
    return false;
  }
  return true;
}

std::optional<Timestamp> VmtNode::newest_nav_stamp() const
{
  const auto & pos = pose_query_.navigation().positions();
  const auto & att = pose_query_.navigation().attitudes();
  if (pos.empty() || att.empty()) {
    return std::nullopt;
  }
  return std::max(pos.newest_stamp(), att.newest_stamp());
}

void VmtNode::insert_attitude(const TimestampedAttitude & a)
{
  if (!accept_measurement_stamp(a.stamp)) {
    return;
  }
  pose_query_.navigation().insert_attitude(a);
  ++diag_.attitude_inserted;
  drain_pending();
}

void VmtNode::insert_position(const TimestampedPosition & p)
{
  if (!accept_measurement_stamp(p.stamp)) {
    return;
  }
  pose_query_.navigation().insert_position(p);
  ++diag_.position_inserted;
  drain_pending();
}

void VmtNode::attitude_callback(const sensor_msgs::msg::Imu::SharedPtr msg)
{
  ++diag_.attitude_received;
  TimestampedAttitude att;
  const auto r = attitude_from_imu(*msg, params_.frames, att);
  if (!r.ok()) {
    ++diag_.attitude_rejected;
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Rejected attitude: %s", to_string(r.status));
    return;
  }
  insert_attitude(att);
}

void VmtNode::position_xyz_callback(
  const geometry_msgs::msg::PointStamped::SharedPtr msg)
{
  ++diag_.position_complete_received;
  TimestampedPosition pos;
  const auto r = position_xyz_from_point(
    *msg, params_.frames, pos, params_.vertical_reference_offset_m);
  if (!r.ok()) {
    ++diag_.position_complete_rejected;
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Rejected position XYZ: %s", to_string(r.status));
    return;
  }
  insert_position(pos);
}

void VmtNode::position_xy_callback(
  const geometry_msgs::msg::PointStamped::SharedPtr msg)
{
  ++diag_.position_xy_received;
  Timestamp stamp = 0;
  double x = 0.0;
  double y = 0.0;
  const auto r = position_xy_from_point(*msg, params_.frames, stamp, x, y);
  if (!r.ok()) {
    ++diag_.unmatched_xy_z;
    return;
  }
  const auto match = split_matcher_.push_xy(stamp, x, y);
  if (match.status == SplitMatchStatus::Matched) {
    ++diag_.position_composed;
    insert_position(match.position);
  } else {
    diag_.unmatched_xy_z = split_matcher_.unmatched_dropped() +
      split_matcher_.pending_xy() + split_matcher_.pending_alt();
  }
}

void VmtNode::altitude_callback(
  const geometry_msgs::msg::PointStamped::SharedPtr msg)
{
  ++diag_.altitude_received;
  Timestamp stamp = 0;
  double z = 0.0;
  const auto r = altitude_from_point(*msg, params_.frames, stamp, z);
  if (!r.ok()) {
    ++diag_.unmatched_xy_z;
    return;
  }
  const auto match = split_matcher_.push_altitude(stamp, z);
  if (match.status == SplitMatchStatus::Matched) {
    ++diag_.position_composed;
    insert_position(match.position);
  } else {
    diag_.unmatched_xy_z = split_matcher_.unmatched_dropped() +
      split_matcher_.pending_xy() + split_matcher_.pending_alt();
  }
}

void VmtNode::camera_info_callback(
  const sensor_msgs::msg::CameraInfo::SharedPtr msg)
{
  ++diag_.camera_info_received;
  CameraCalibration calib;
  Timestamp stamp = 0;
  const auto r = camera_info_from_msg(*msg, params_.frames, calib, stamp);
  if (!r.ok()) {
    ++diag_.camera_info_rejected;
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Rejected CameraInfo: %s", to_string(r.status));
    return;
  }
  if (!accept_measurement_stamp(stamp)) {
    return;
  }
  if (calibration_ready_) {
    if (!calibrations_compatible(calibration_, calib)) {
      calibration_compatible_ = false;
      RCLCPP_ERROR(
        get_logger(),
        "CameraInfo change incompatible with latched calibration; "
        "refusing image processing until restart");
      ++diag_.camera_info_rejected;
      return;
    }
    // Compatible static reuse — keep latched calibration.
    return;
  }
  calibration_ = calib;
  calibration_ready_ = true;
  calibration_compatible_ = true;
  ++diag_.calibration_valid;
  RCLCPP_INFO(
    get_logger(),
    "Latched CameraCalibration %dx%d fx=%.2f fy=%.2f",
    calib.image_width, calib.image_height, calib.K(0, 0), calib.K(1, 1));
  drain_pending();
}

void VmtNode::image_callback(const sensor_msgs::msg::Image::SharedPtr msg)
{
  ++diag_.images_received;
  if (!running_) {
    ++diag_.images_ignored_stopped;
    const auto ignored = stamp_from_ros(msg->header.stamp);
    if (ignored && accept_measurement_stamp(*ignored) &&
      (!newest_ignored_image_ns_ || *ignored > *newest_ignored_image_ns_))
    {
      newest_ignored_image_ns_ = *ignored;
    }
    return;
  }
  cv::Mat image;
  Timestamp stamp = 0;
  const auto r = image_from_msg(*msg, params_.frames, image, stamp);
  if (!r.ok()) {
    ++diag_.images_rejected_conversion;
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Rejected image: %s", to_string(r.status));
    return;
  }
  if (!accept_measurement_stamp(stamp)) {
    return;
  }
  if (restart_boundary_ns_ && stamp <= *restart_boundary_ns_) {
    ++diag_.images_before_restart;
    return;
  }
  if (calibration_ready_ && calibration_.image_width > 0 &&
    (image.cols != calibration_.image_width ||
     image.rows != calibration_.image_height))
  {
    ++diag_.images_rejected_conversion;
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Image size %dx%d incompatible with calibration %dx%d",
      image.cols, image.rows, calibration_.image_width,
      calibration_.image_height);
    return;
  }
  PendingDropReason drop = PendingDropReason::None;
  pending_.enqueue(stamp, image, &drop);
  drain_pending();
}

void VmtNode::drain_pending()
{
  if (!running_) {
    return;
  }
  pending_.drain(
    pose_query_,
    extrinsics_ready_,
    calibration_ready_,
    calibration_compatible_,
    newest_nav_stamp(),
    [this](const PendingImage & pending, const CameraPose & camera) {
      PendingProcessOutcome out;
      FrameProcessResult result;
      std::string message;
      const FrameStatus st = processor_.process_frame(
        pending.image, pending.stamp, calibration_, camera, result, &message);
      out.frame_result = result;
      out.message = message;
      if (st == FrameStatus::Ok) {
        out.processed = true;
        diag_.decoded_markers += static_cast<std::uint64_t>(result.decoded_count);
        const auto n = processor_.tracks().size();
        if (n > diag_.tracks_maintained_peak) {
          diag_.tracks_maintained_peak = n;
        }
        publish_after_frame(pending, camera, result);
      } else if (st == FrameStatus::RepeatedFrameStamp ||
        st == FrameStatus::OutOfOrderFrame)
      {
        out.processed = false;
        out.drop_reason = PendingDropReason::ProcessRejected;
      } else {
        out.processed = false;
        out.drop_reason = PendingDropReason::ProcessRejected;
        if (st == FrameStatus::InvalidCameraPose) {
          ++diag_.nav_interp_failures;
        }
      }
      return out;
    });
}

void VmtNode::status_timer_callback()
{
  const auto & pd = pending_.diagnostics();
  RCLCPP_INFO_THROTTLE(
    get_logger(), *get_clock(),
    static_cast<uint64_t>(std::max(500, params_.status_log_period_ms)),
    "vmt_node status: processing=%s goal=%s ignored=%lu before_restart=%lu "
    "img=%lu calib=%lu att=%lu/%lu pos=%lu pending=%zu "
    "proc=%lu drop(dup/ovf/to/nav)=%lu/%lu/%lu/%lu decoded=%lu tracks_peak=%lu "
    "det_pub=%lu img_pub=%lu mk_pub=%lu ext=%s clock_resets=%lu stale_rej=%lu",
    running_ ? "RUNNING" : "STOPPED",
    has_goal() ? "active" : "none",
    static_cast<unsigned long>(diag_.images_ignored_stopped),
    static_cast<unsigned long>(diag_.images_before_restart),
    static_cast<unsigned long>(diag_.images_received),
    static_cast<unsigned long>(diag_.calibration_valid),
    static_cast<unsigned long>(diag_.attitude_inserted),
    static_cast<unsigned long>(diag_.attitude_received),
    static_cast<unsigned long>(diag_.position_inserted),
    pending_.size(),
    static_cast<unsigned long>(pd.processed),
    static_cast<unsigned long>(pd.dropped_duplicate),
    static_cast<unsigned long>(pd.dropped_overflow),
    static_cast<unsigned long>(pd.dropped_timeout),
    static_cast<unsigned long>(pd.dropped_navigation),
    static_cast<unsigned long>(diag_.decoded_markers),
    static_cast<unsigned long>(diag_.tracks_maintained_peak),
    static_cast<unsigned long>(diag_.detections_published),
    static_cast<unsigned long>(diag_.image_tracks_published),
    static_cast<unsigned long>(diag_.markers_published),
    extrinsics_ready_ ? "ok" : "waiting",
    static_cast<unsigned long>(diag_.clock_resets),
    static_cast<unsigned long>(diag_.stale_pre_reset_rejected));
}

}  // namespace vmt
