#include "nam_node.hpp"

#include "landmark_augmentation.hpp"
#include "visual/feature_detector.hpp"
#include "visual/image_conversion.hpp"
#include "visual_measurements.hpp"

#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace nam
{

namespace
{

const char * phase_name(LifecyclePhase p)
{
  switch (p) {
    case LifecyclePhase::Collecting: return "Collecting";
    case LifecyclePhase::ActivationPending: return "ActivationPending";
    case LifecyclePhase::Initialized: return "Initialized";
  }
  return "Unknown";
}

}  // namespace

NamNode::NamNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("nam_node", options)
{
  std::string error;
  if (!load_nam_config_from_node(*this, config_, error) ||
    !load_nam_ros_adapter_config_from_node(*this, adapter_, error))
  {
    RCLCPP_FATAL(get_logger(), "NAM parameter error: %s", error.c_str());
    throw std::runtime_error("nam_node: invalid parameters: " + error);
  }
  frames_.world_frame_id = adapter_.world_frame_id;
  frames_.body_frame_id = adapter_.body_frame_id;

  payload_extrinsics_ = make_default_slam_payload_camera_model().extrinsics;
  cam_domain_ = (adapter_.camera_image_domain == "rectified")
                  ? CameraImageDomain::Rectified
                  : CameraImageDomain::Raw;

  lifecycle_ = std::make_unique<NavigationLifecycle>(config_);
  lifecycle_->set_visual_frame_hooks(
    &NamNode::on_cycle_camera_prior_thunk,
    &NamNode::fill_visual_frame_observations_thunk,
    this,
    &NamNode::on_after_visual_frame_thunk,
    &NamNode::on_visual_correction_result_thunk);
  pending_frames_ = visual::PendingFrameStore(
    static_cast<std::size_t>(
      std::max(1, config_.feature_management.Feature_pending_frame_max)));
  visual_fe_.set_optical_flow_config(config_.optical_flow);
  visual_fe_.set_feature_config(config_.feature_management);
  visual_fe_.set_recovery_config(config_.mapped_recovery);
  visual_fe_.set_measurement_config(config_.visual_measurement);
  // Descriptors belong to landmarks, so their bound is the map capacity.
  visual_fe_.descriptor_store().set_capacity(config_.max_landmarks());
  map_management_cfg_ = config_.map_management.to_management_config();
  visual_fe_.set_motion_priority_enable(map_management_cfg_.Motion_priority_enable);
  landmark_table_ = LandmarkManagementTable(config_.max_landmarks());
  if (map_management_cfg_.Map_management_enable &&
      static_cast<std::size_t>(config_.feature_management.Feature_max_mapped_tracks) <
      config_.max_landmarks())
  {
    RCLCPP_WARN(
      get_logger(),
      "Feature_max_mapped_tracks (%d) < Max_landmarks (%zu): at most %d landmarks "
      "can be tracked at once",
      config_.feature_management.Feature_max_mapped_tracks, config_.max_landmarks(),
      config_.feature_management.Feature_max_mapped_tracks);
  }
  {
    CameraPoseHistoryConfig ph;
    ph.max_poses = config_.landmark_initialization.Camera_pose_history_max;
    camera_pose_history_ = CameraPoseHistory(ph);
  }
  progressive_init_bank_.set_config(
    config_.landmark_initialization.to_init_config().progressive);
  open_birth_log();

  // Freeze parameters: the estimator is built from this exact config.
  param_guard_ = install_nam_parameter_immutability_guard(*this);

  create_interfaces();

  // Backward clock jumps (e.g. looped bag with use_sim_time) are a fault.
  rcl_jump_threshold_t threshold;
  threshold.on_clock_change = false;
  threshold.min_forward.nanoseconds = 0;    // disabled
  threshold.min_backward.nanoseconds = -1;  // any backward jump
  jump_handler_ = get_clock()->create_jump_callback(
    nullptr,
    [this](const rcl_time_jump_t & jump) {on_clock_jump(jump);},
    threshold);

  publish_lifecycle_state_if_changed(true);

  RCLCPP_INFO(
    get_logger(),
    "NAM node ready: world=%s body=%s init_mode=%d position_path=%d "
    "velocity_aiding=%s altitude_source=%s covariance_policy=%s "
    "reorder_window_ms=%.1f (acquisition-driven watermark, no activation flush)",
    adapter_.world_frame_id.c_str(), adapter_.body_frame_id.c_str(),
    config_.lifecycle.Initialization_mode,
    config_.lifecycle.Position_initialization_mode,
    config_.measurements.Velocity_aiding_enable ? "on" : "off",
    to_string(adapter_.altitude_source), to_string(adapter_.covariance_policy),
    config_.measurement_buffering.Measurement_reorder_window_ms);
}

void NamNode::create_interfaces()
{
  callback_group_ =
    create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::SubscriptionOptions sub_opts;
  sub_opts.callback_group = callback_group_;

  const rclcpp::QoS sensor_qos =
    rclcpp::SensorDataQoS().keep_last(static_cast<size_t>(adapter_.sensor_queue_depth));

  sub_imu_ = create_subscription<sensor_msgs::msg::Imu>(
    adapter_.attitude_topic, sensor_qos,
    [this](const sensor_msgs::msg::Imu::ConstSharedPtr msg) {handle_imu(*msg);},
    sub_opts);

  // Only the active initialization position path is subscribed (the
  // lifecycle would skip the other path's observations anyway).
  if (config_.lifecycle.position_path() == PositionInitializationPath::Xyz) {
    sub_xyz_ = create_subscription<geometry_msgs::msg::PointStamped>(
      adapter_.position_xyz_topic, sensor_qos,
      [this](const geometry_msgs::msg::PointStamped::ConstSharedPtr msg) {
        handle_position_xyz(*msg);
      },
      sub_opts);
  } else {
    sub_xy_ = create_subscription<geometry_msgs::msg::PointStamped>(
      adapter_.position_xy_topic, sensor_qos,
      [this](const geometry_msgs::msg::PointStamped::ConstSharedPtr msg) {
        handle_position_xy(*msg);
      },
      sub_opts);
    if (adapter_.altitude_source == AltitudeSource::PointStamped) {
      sub_alt_point_ = create_subscription<geometry_msgs::msg::PointStamped>(
        adapter_.altitude_point_topic, sensor_qos,
        [this](const geometry_msgs::msg::PointStamped::ConstSharedPtr msg) {
          handle_altitude_point(*msg);
        },
        sub_opts);
    }
#ifdef NAM_HAVE_MAVROS
    else {
      sub_alt_mavros_ = create_subscription<mavros_msgs::msg::Altitude>(
        adapter_.altitude_topic, sensor_qos,
        [this](const mavros_msgs::msg::Altitude::ConstSharedPtr msg) {
          handle_altitude_mavros(*msg);
        },
        sub_opts);
    }
#endif
  }

  if (config_.measurements.Velocity_aiding_enable) {
    sub_vel_ =
      create_subscription<geometry_msgs::msg::TwistWithCovarianceStamped>(
      adapter_.velocity_world_topic, sensor_qos,
      [this](const geometry_msgs::msg::TwistWithCovarianceStamped::ConstSharedPtr msg) {
        handle_velocity_world(*msg);
      },
      sub_opts);
  }

  pub_odom_ = create_publisher<nav_msgs::msg::Odometry>(
    adapter_.odometry_topic, rclcpp::QoS(10));
  if (!adapter_.path_topic.empty()) {
    pub_path_ = create_publisher<nav_msgs::msg::Path>(
      adapter_.path_topic, rclcpp::QoS(10));
    path_msg_.header.frame_id = adapter_.world_frame_id;
  }
  if (!adapter_.landmarks_topic.empty()) {
    pub_landmarks_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      adapter_.landmarks_topic, rclcpp::QoS(10));
  }
  pub_state_ = create_publisher<std_msgs::msg::UInt8>(
    adapter_.lifecycle_state_topic, rclcpp::QoS(1).transient_local().reliable());

  if (adapter_.visual_frontend_enable) {
    // CameraInfo: reliable keep_last (common latched/static calibration pub).
    const rclcpp::QoS info_qos =
      rclcpp::QoS(rclcpp::KeepLast(static_cast<size_t>(adapter_.camera_info_queue_depth)))
        .reliable();
    sub_cam_info_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      adapter_.cam_info_topic, info_qos,
      [this](const sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {
        handle_camera_info(*msg);
      },
      sub_opts);
    sub_image_ = create_subscription<sensor_msgs::msg::Image>(
      adapter_.cam_image_topic, sensor_qos,
      [this](const sensor_msgs::msg::Image::ConstSharedPtr msg) {
        handle_image(*msg);
      },
      sub_opts);
    if (adapter_.diagnostic_image_enable) {
      // SensorDataQoS (best-effort) matches Plot2 Image_input=standard subscribers.
      pub_diag_image_ = create_publisher<sensor_msgs::msg::Image>(
        adapter_.diagnostic_image_topic, rclcpp::SensorDataQoS().keep_last(2));
    }
    RCLCPP_INFO(
      get_logger(),
      "Visual frontend enabled: image=%s info=%s domain=%s diag=%s",
      adapter_.cam_image_topic.c_str(), adapter_.cam_info_topic.c_str(),
      adapter_.camera_image_domain.c_str(),
      adapter_.diagnostic_image_enable ? "on" : "off");
  }

  srv_enable_ = create_service<std_srvs::srv::SetBool>(
    adapter_.enable_service,
    std::bind(&NamNode::on_enable, this, std::placeholders::_1, std::placeholders::_2),
    rclcpp::ServicesQoS(), callback_group_);
  srv_diagnostic_inject_ = create_service<std_srvs::srv::Trigger>(
    adapter_.diagnostic_inject_service,
    std::bind(
      &NamNode::on_diagnostic_inject, this, std::placeholders::_1,
      std::placeholders::_2),
    rclcpp::ServicesQoS(), callback_group_);
}

void NamNode::handle_camera_info(const sensor_msgs::msg::CameraInfo & msg)
{
  ++counters_.visual.camera_info_received;
  if (!adapter_.expected_camera_frame.empty() &&
      !msg.header.frame_id.empty() &&
      msg.header.frame_id != adapter_.expected_camera_frame) {
    ++counters_.visual.camera_info_rejected;
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "CameraInfo frame_id '%s' != expected '%s'",
      msg.header.frame_id.c_str(), adapter_.expected_camera_frame.c_str());
    return;
  }
  const std::uint64_t before_identical = cal_life_.identical_repeat_count;
  const std::uint64_t before_gen =
    (cal_life_.state == CalibrationLifecycleState::Valid) ? cal_life_.calibration.generation : 0;
  if (!apply_camera_info_to_lifecycle(
        cal_life_, msg, cam_domain_, payload_extrinsics_)) {
    ++counters_.visual.camera_info_rejected;
    // Fail-closed: suspend image admission (state Invalid) and drop retained
    // frames so OF cannot span an invalid calibration interval.
    frames_store_.clear();
    visual_fe_.reset();
    have_last_image_stamp_ = false;
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Rejected CameraInfo (unsupported/invalid); cleared frame store; "
      "visual admission suspended until valid calibration");
    return;
  }
  if (cal_life_.identical_repeat_count > before_identical) {
    ++counters_.visual.camera_info_identical;
    return;
  }
  ++counters_.visual.camera_info_accepted;
  // Material change: drop retained frames (cannot mix generations).
  if (before_gen != 0 && cal_life_.calibration.generation != before_gen) {
    frames_store_.clear();
    visual_fe_.reset();
    have_last_image_stamp_ = false;
    RCLCPP_INFO(
      get_logger(),
      "Material CameraInfo change → generation %lu; cleared frame store",
      static_cast<unsigned long>(cal_life_.calibration.generation));
  }
}

void NamNode::handle_image(const sensor_msgs::msg::Image & msg)
{
  ++counters_.visual.images_received;
  if (cal_life_.state != CalibrationLifecycleState::Valid) {
    ++counters_.visual.images_before_calibration;
    ++counters_.visual.images_rejected;
    return;
  }
  auto stamp_opt = stamp_from_ros(msg.header.stamp);
  if (!stamp_opt) {
    ++counters_.visual.invalid_stamp;
    ++counters_.visual.images_rejected;
    return;
  }
  const Timestamp stamp = *stamp_opt;
  if (have_last_image_stamp_) {
    if (stamp == last_image_stamp_) {
      ++counters_.visual.duplicate_stamp;
      ++counters_.visual.images_rejected;
      return;
    }
    if (stamp < last_image_stamp_) {
      ++counters_.visual.out_of_order_stamp;
      ++counters_.visual.images_rejected;
      return;
    }
  }
  if (!adapter_.expected_camera_frame.empty() &&
      !msg.header.frame_id.empty() &&
      msg.header.frame_id != adapter_.expected_camera_frame) {
    ++counters_.visual.calibration_mismatch;
    ++counters_.visual.images_rejected;
    return;
  }

  cv_bridge::CvImageConstPtr cv_ptr;
  try {
    cv_ptr = cv_bridge::toCvCopy(msg, msg.encoding);
  } catch (const cv_bridge::Exception &) {
    ++counters_.visual.unsupported_encoding;
    ++counters_.visual.images_rejected;
    return;
  }

  auto conv = visual::convert_to_grayscale_8u(cv_ptr->image, msg.encoding);
  if (conv.status == visual::ImageConversionStatus::UnsupportedEncoding) {
    ++counters_.visual.unsupported_encoding;
    ++counters_.visual.images_rejected;
    return;
  }
  if (conv.status != visual::ImageConversionStatus::Ok) {
    ++counters_.visual.images_rejected;
    return;
  }

  visual::CameraFrame frame;
  frame.acquisition_stamp = stamp;
  frame.sequence = ++image_sequence_;
  frame.calibration_generation = cal_life_.calibration.generation;
  frame.optical_frame = msg.header.frame_id.empty()
                          ? cal_life_.calibration.optical_frame
                          : msg.header.frame_id;
  frame.gray = conv.gray;

  if (!frames_store_.admit(frame, cal_life_.calibration)) {
    ++counters_.visual.calibration_mismatch;
    ++counters_.visual.images_rejected;
    return;
  }

  ++counters_.visual.images_accepted;
  counters_.visual.last_width = frame.gray.cols;
  counters_.visual.last_height = frame.gray.rows;
  if (!counters_.visual.have_first_accepted) {
    counters_.visual.first_accepted_stamp = stamp;
    counters_.visual.have_first_accepted = true;
  }
  counters_.visual.latest_accepted_stamp = stamp;
  last_image_stamp_ = stamp;
  have_last_image_stamp_ = true;

  const bool map_aware = config_.feature_management.Feature_map_aware_enable &&
                         config_.feature_management.Feature_frontend_enable;

  if (map_aware && cal_life_.state == CalibrationLifecycleState::Valid) {
    // Gate P: retain frame until chronological prior release, then process once.
    // Defer pending/camera admission until the estimator is initialized so the
    // pre-activation image flood cannot overflow the pending store and leave
    // unpaired camera events (NAM-A3.7 live mapping).
    if (!lifecycle_->is_initialized()) {
      // Frame retained in frames_store_ only; no estimator coupling yet.
    } else {
      const auto pst =
        pending_frames_.admit(frame, cal_life_.calibration);
      if (pst == visual::PendingFrameStatus::Overflow) {
        ++counters_.pending_frame_overflow;
      }

      // Camera events must stay paired with pending images.
      if (config_.camera_time_prior.Camera_prior_enable &&
          pst == visual::PendingFrameStatus::Ok)
      {
        CameraEvent ce;
        ce.acquisition_stamp = stamp;
        ce.sequence = frame.sequence;
        ce.calibration_generation = frame.calibration_generation;
        ce.event_id = frame.sequence;
        const CameraEventAdmitResult car =
          lifecycle_->admit_camera_event(ce, cal_life_.calibration);
        if (car.status == CameraPriorStatus::Pending ||
            car.status == CameraPriorStatus::Ok)
        {
          ++counters_.camera_events_admitted;
        }
        if (car.released_priors.empty() &&
            car.status != CameraPriorStatus::Pending &&
            car.status != CameraPriorStatus::Ok)
        {
          ++counters_.camera_priors_rejected;
        }
        process_released_camera_priors(car.released_priors);
      }
    }
  } else {
    // Candidate-only legacy path (A3.3): FE before optional prior bookkeeping.
    if (config_.feature_management.Feature_frontend_enable) {
      const visual::CameraFrame * prev = frames_store_.previous();
      const visual::CameraFrame * latest = frames_store_.latest();
      if (latest != nullptr) {
        last_fe_result_ = visual_fe_.process_frame(
          prev, *latest, mapped_excl_, target_excl_);
      }
    }
    if (config_.camera_time_prior.Camera_prior_enable &&
        cal_life_.state == CalibrationLifecycleState::Valid)
    {
      CameraEvent ce;
      ce.acquisition_stamp = stamp;
      ce.sequence = frame.sequence;
      ce.calibration_generation = frame.calibration_generation;
      ce.event_id = frame.sequence;
      const CameraEventAdmitResult car =
        lifecycle_->admit_camera_event(ce, cal_life_.calibration);
      if (car.status == CameraPriorStatus::Pending ||
          car.status == CameraPriorStatus::Ok)
      {
        ++counters_.camera_events_admitted;
      }
      for (const auto & pr : car.released_priors) {
        if (pr.ok()) {
          ++counters_.camera_priors_ok;
        } else {
          ++counters_.camera_priors_rejected;
        }
      }
      if (car.released_priors.empty() &&
          car.status != CameraPriorStatus::Pending &&
          car.status != CameraPriorStatus::Ok)
      {
        ++counters_.camera_priors_rejected;
      }
    }
  }

  if (const visual::CameraFrame * latest = frames_store_.latest()) {
    maybe_publish_diagnostic_image(*latest);
  }
}

void NamNode::on_cycle_camera_prior_thunk(
  void * ctx, const CameraPriorResult & prior)
{
  static_cast<NamNode *>(ctx)->on_cycle_camera_prior(prior);
}

bool NamNode::fill_visual_frame_observations_thunk(
  void * ctx,
  Timestamp acquisition_stamp,
  std::uint64_t frame_sequence,
  VisualFrameObservations & out)
{
  return static_cast<NamNode *>(ctx)->fill_visual_frame_observations(
    acquisition_stamp, frame_sequence, out);
}

void NamNode::on_after_visual_frame_thunk(
  void * ctx, Timestamp acquisition_stamp, std::uint64_t frame_sequence)
{
  static_cast<NamNode *>(ctx)->on_after_visual_frame(
    acquisition_stamp, frame_sequence);
}

void NamNode::on_visual_correction_result_thunk(
  void * ctx, const VisualFrameObservations & frame,
  const VisualFrameCorrectionResult & result)
{
  auto * self = static_cast<NamNode *>(ctx);
  if (self->map_management_cfg_.Map_management_enable) {
    note_visual_correction_outcomes(self->landmark_table_, frame, result);
  }
}

void NamNode::open_birth_log()
{
  std::string path = adapter_.landmark_init_birth_log;
  if (path.empty()) {
    const char * env = std::getenv("NAM_QA_A1_BIRTH_LOG");
    path = env != nullptr ? env : "";
  }
  if (path.empty()) {
    return;
  }
  birth_log_.open(path, std::ios::app);
  if (!birth_log_) {
    RCLCPP_WARN(get_logger(), "Cannot open landmark birth log '%s'", path.c_str());
    return;
  }
  birth_log_.precision(9);
  birth_log_.seekp(0, std::ios::end);
  if (birth_log_.tellp() == std::streampos(0)) {
    birth_log_ << "stamp_ns,track_id,lm_id,mx,my,mz,rho_f,alpha_f,valid_count,"
                  "parallax_raw,depth_cur,reproj_rmse,v_h_mps,tilt_rate_radps,"
                  "stamp_anchor_ns,u_anchor,v_anchor,u_curr,v_curr\n"
               << std::flush;
  }
  RCLCPP_INFO(get_logger(), "Landmark birth log: %s", path.c_str());
}

void NamNode::log_births(const std::vector<LandmarkBirthTelemetry> & births)
{
  if (!birth_log_.is_open() || births.empty()) {
    return;
  }
  for (const LandmarkBirthTelemetry & b : births) {
    birth_log_ << b.stamp << ',' << b.track_id << ',' << b.landmark_id << ','
               << b.position(0) << ',' << b.position(1) << ',' << b.position(2)
               << ',' << b.rho_filtered << ',' << b.alpha_filtered << ','
               << b.valid_count << ',' << b.parallax_raw_rad << ','
               << b.depth_current_m << ',' << b.reprojection_rmse_px << ','
               << b.v_horizontal_mps << ',' << b.tilt_rate_radps << ','
               << b.stamp_anchor << ','
               << b.u_anchor << ',' << b.v_anchor << ','
               << b.u_curr << ',' << b.v_curr << '\n';
  }
  birth_log_.flush();
}

void NamNode::on_after_visual_frame(
  Timestamp acquisition_stamp, std::uint64_t /*frame_sequence*/)
{
  if (!config_.landmark_initialization.Landmark_init_enable ||
      lifecycle_ == nullptr)
  {
    return;
  }
  const CameraModelConfig * cam = lifecycle_->active_camera_model();
  if (cam == nullptr) {
    return;
  }
  auto cfg = config_.landmark_initialization.to_init_config();
  MapManagementContext management{
    map_management_cfg_, landmark_table_, map_management_diag_,
    &last_fe_result_.projections, last_fe_result_.image_motion};
  if (cfg.progressive.Progressive_init_enable) {
    std::vector<visual::TrackId> active;
    for (const visual::CandidateTrack * t : visual_fe_.registry().active_tracks()) {
      active.push_back(t->id);
    }
    progressive_init_bank_.prune_to_active(active);
  }
  std::vector<LandmarkBirthTelemetry> births;
  std::vector<visual::TrackId> promoted;
  const std::size_t n = run_autonomous_landmark_initialization(
    lifecycle_->processor_mutable().filter_mutable(),
    visual_fe_.registry(),
    camera_pose_history_,
    *cam,
    acquisition_stamp,
    cfg,
    next_landmark_id_,
    landmark_init_diag_,
    &promoted,
    &management,
    &progressive_init_bank_,
    &births);
  log_births(births);
  if (!promoted.empty()) {
    recent_birth_ids_.clear();
    for (const visual::TrackId tid : promoted) {
      if (const auto * mt = visual_fe_.registry().find_mapped(tid)) {
        recent_birth_ids_.insert(mt->landmark_id);
      }
    }
    recent_birth_ttl_frames_ = 8;
  } else if (recent_birth_ttl_frames_ > 0) {
    --recent_birth_ttl_frames_;
    if (recent_birth_ttl_frames_ == 0) {
      recent_birth_ids_.clear();
    }
  }
  if (
    n > 0 || landmark_init_diag_.velocity_deferred > 0 ||
    landmark_init_diag_.tilt_rate_deferred > 0)
  {
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "NAM_A4_INIT births=%zu map=%zu attempts=%llu success=%llu "
      "rej_par=%llu rej_base=%llu rej_other=%llu vel_defer=%llu tilt_defer=%llu",
      n,
      lifecycle_->processor().filter().landmark_count(),
      static_cast<unsigned long long>(landmark_init_diag_.attempts),
      static_cast<unsigned long long>(landmark_init_diag_.successes),
      static_cast<unsigned long long>(landmark_init_diag_.rejected_parallax),
      static_cast<unsigned long long>(landmark_init_diag_.rejected_baseline),
      static_cast<unsigned long long>(landmark_init_diag_.rejected_other),
      static_cast<unsigned long long>(landmark_init_diag_.velocity_deferred),
      static_cast<unsigned long long>(landmark_init_diag_.tilt_rate_deferred));
  }
  if (map_management_cfg_.Map_management_enable) {
    // Cumulative counters: throttling loses no information.
    const auto & md = map_management_diag_;
    const auto by_reason = [&md](LandmarkRemovalReason r) {
        return static_cast<unsigned long long>(
          md.removals_by_reason[static_cast<std::size_t>(r)]);
      };
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "NAM_A5_MAP removals=%llu births=%llu map=%zu max=%zu active=%zu "
      "births_after_replace=%llu deferred=%llu protected_skips=%llu tx_fail=%llu "
      "rm_invalid=%llu rm_lost=%llu rm_old_oov=%llu rm_capacity=%llu rm_weak=%llu",
      static_cast<unsigned long long>(md.removals),
      static_cast<unsigned long long>(landmark_init_diag_.successes),
      lifecycle_->processor().filter().landmark_count(),
      lifecycle_->processor().filter().max_landmarks(),
      visual_fe_.registry().active_mapped_count(),
      static_cast<unsigned long long>(md.births_after_replace),
      static_cast<unsigned long long>(md.capacity_deferred),
      static_cast<unsigned long long>(md.protected_skips),
      static_cast<unsigned long long>(md.transaction_failures),
      by_reason(LandmarkRemovalReason::InvalidGeometry),
      by_reason(LandmarkRemovalReason::PersistentlyLostVisible),
      by_reason(LandmarkRemovalReason::OldOutOfView),
      by_reason(LandmarkRemovalReason::CapacityReplacement),
      by_reason(LandmarkRemovalReason::PersistentlyWeak));
  }
}

void NamNode::on_cycle_camera_prior(const CameraPriorResult & prior)
{
  // Same FE path as process_released_camera_priors, invoked inside the cycle
  // after temporary prior (Alt B) so VisualFrame can correct before tail.
  if (prior.ok()) {
    CameraPoseRecord rec;
    rec.acquisition_stamp = prior.requested_epoch;
    rec.frame_sequence = prior.camera_sequence;
    rec.calibration_generation = prior.calibration_generation;
    rec.pose = prior.camera_pose;
    if (prior.P_RR.n_rows == 13 && prior.P_RR.n_cols == 13) {
      rec.P_RR = prior.P_RR;
      rec.has_P_RR = true;
    }
    (void)camera_pose_history_.insert(rec);
  }
  std::vector<CameraPriorResult> one{prior};
  process_released_camera_priors(one);

  // Package ActiveMapped tracks observed at this prior's stamp for VisualFrame.
  VisualFrameObservations pack;
  pack.acquisition_stamp = prior.requested_epoch;
  pack.frame_sequence = prior.camera_sequence;
  pack.calibration_generation = prior.calibration_generation;
  for (const visual::MappedTrack * mt :
       visual_fe_.registry().active_mapped_tracks())
  {
    if (mt == nullptr || mt->landmark_id == 0) {
      continue;
    }
    if (mt->latest_stamp != prior.requested_epoch) {
      continue;
    }
    VisualObservation obs;
    obs.landmark_id = mt->landmark_id;
    obs.track_id = mt->id;
    obs.u = mt->u;
    obs.v = mt->v;
    obs.source = VisualAssociationSource::MappedOpticalFlow;
    obs.eligibility = VisualObservationEligibility::Eligible;
    pack.observations.push_back(obs);
  }
  last_visual_frame_obs_ = std::move(pack);
  have_last_visual_frame_obs_ = true;
}

bool NamNode::fill_visual_frame_observations(
  Timestamp acquisition_stamp,
  std::uint64_t frame_sequence,
  VisualFrameObservations & out)
{
  if (!have_last_visual_frame_obs_) {
    return false;
  }
  if (last_visual_frame_obs_.frame_sequence != frame_sequence &&
      frame_sequence != 0)
  {
    return false;
  }
  if (last_visual_frame_obs_.acquisition_stamp != acquisition_stamp &&
      acquisition_stamp != 0)
  {
    // Allow sequence-only match when stamps align via prior packaging.
    if (last_visual_frame_obs_.frame_sequence != frame_sequence) {
      return false;
    }
  }
  out = last_visual_frame_obs_;
  return true;
}

void NamNode::process_released_camera_priors(
  const std::vector<CameraPriorResult> & priors)
{
  for (const auto & pr : priors) {
    const std::uint64_t seq = pr.camera_sequence;
    // Avoid double-counting when cycle hook already processed this sequence.
    if (seq != 0 && pending_frames_.was_processed(seq)) {
      ++counters_.duplicate_frame_skips;
      continue;
    }
    if (pr.ok()) {
      ++counters_.camera_priors_ok;
    } else {
      ++counters_.camera_priors_rejected;
    }

    if (!config_.feature_management.Feature_frontend_enable) {
      continue;
    }

    if (seq == 0) {
      continue;
    }
    auto taken = pending_frames_.take(seq);
    if (!taken.has_value()) {
      ++counters_.pending_frame_expired;
      continue;
    }

    visual::MapAwareInput input;
    input.prior = pr;
    input.calibration = taken->calibration;
    input.target_exclusion = target_excl_;
    input.map_nonempty = lifecycle_->processor().filter().landmark_count() > 0;

    // Authoritative landmark means for projection (read-only, serialized).
    const auto & filt = lifecycle_->processor().filter();
    for (const auto & slot : filt.landmark_slots()) {
      if (auto pos = filt.landmark_position(slot.id)) {
        input.landmark_ids.push_back(slot.id);
        input.landmark_means.push_back(*pos);
      }
      if (auto i0 = filt.landmark_state_index(slot.id)) {
        input.landmark_state_index0_by_id[slot.id] = *i0;
      }
    }
    // Sync mapped tracks + descriptor metadata with authoritative IDs.
    visual_fe_.registry().sync_landmarks(input.landmark_ids);
    visual_fe_.descriptor_store().retain_only(input.landmark_ids);
    if (map_management_cfg_.Map_management_enable) {
      landmark_table_.sync(input.landmark_ids, taken->frame.acquisition_stamp);
    }

    const visual::CameraFrame * prev =
      have_last_processed_frame_ ? &last_processed_frame_ : nullptr;
    last_fe_result_ =
      visual_fe_.process_map_aware_frame(prev, taken->frame, input);
    if (last_fe_result_.status == visual::FrontendStatus::DuplicateFrame) {
      ++counters_.duplicate_frame_skips;
    } else {
      ++counters_.map_aware_frames_processed;
      last_processed_frame_ = taken->frame;
      last_processed_frame_.gray = taken->frame.gray.clone();
      have_last_processed_frame_ = true;
      const auto st = last_fe_result_.status;
      if (map_management_cfg_.Map_management_enable &&
          st != visual::FrontendStatus::IncompatibleFrame &&
          st != visual::FrontendStatus::InvalidConfig)
      {
        update_landmark_management_from_frontend(
          landmark_table_, last_fe_result_.projections,
          last_fe_result_.image_motion, visual_fe_.registry(), target_excl_,
          input.calibration.intrinsics, map_management_cfg_,
          taken->frame.acquisition_stamp);
      }
    }
    pending_frames_.mark_processed(seq);
  }
}

void NamNode::maybe_publish_diagnostic_image(const visual::CameraFrame & frame)
{
  if (!adapter_.diagnostic_image_enable || !pub_diag_image_) {
    return;
  }
  cv_bridge::CvImage out;
  if (auto st = stamp_to_ros(frame.acquisition_stamp)) {
    out.header.stamp = *st;
  }
  out.header.frame_id = frame.optical_frame;
  if (config_.feature_management.Feature_frontend_enable) {
    cv::Mat overlay = visual_fe_.render_frontend_overlay(
      frame, last_fe_result_, adapter_.feature_diagnostic_masks_enable, false);
    // Cyan: newly initialized landmarks (still in recent_birth_ids_).
    for (const LandmarkId id : recent_birth_ids_) {
      if (const auto * mt =
            visual_fe_.registry().find_mapped_by_landmark(id))
      {
        const cv::Point2f p(static_cast<float>(mt->u), static_cast<float>(mt->v));
        cv::circle(overlay, p, 5, cv::Scalar(255, 255, 0), 2, cv::LINE_AA);
      }
    }
    if (map_management_cfg_.Map_management_enable) {
      char hud[160];
      std::snprintf(
        hud, sizeof(hud),
        "EKF map=%zu/%zu births=%llu rm=%llu active=%zu",
        lifecycle_->processor().filter().landmark_count(),
        lifecycle_->processor().filter().max_landmarks(),
        static_cast<unsigned long long>(landmark_init_diag_.successes),
        static_cast<unsigned long long>(map_management_diag_.removals),
        visual_fe_.registry().active_mapped_count());
      cv::putText(
        overlay, hud, cv::Point(8, 32), cv::FONT_HERSHEY_SIMPLEX, 0.4,
        cv::Scalar(240, 240, 240), 1, cv::LINE_AA);
    }
    out.encoding = "bgr8";
    out.image = overlay;
  } else {
    out.encoding = "mono8";
    out.image = frame.gray;  // shared; publisher serializes a copy
  }
  pub_diag_image_->publish(*out.toImageMsg());
}

void NamNode::on_clock_jump(const rcl_time_jump_t & jump)
{
  if (jump.delta.nanoseconds < 0) {
    if (!clock_fault_.exchange(true)) {
      RCLCPP_ERROR(
        get_logger(),
        "Backward clock jump of %.3f s detected: NAM latched a clock fault and "
        "will reject further sensor input (no reset in this slice).",
        static_cast<double>(jump.delta.nanoseconds) * 1e-9);
    }
  }
}

void NamNode::note_conversion(const ConversionResult & r, ModalityCounters & c)
{
  switch (r.status) {
    case ConversionStatus::Ok: break;
    case ConversionStatus::InvalidStamp: ++c.invalid_stamp; break;
    case ConversionStatus::FrameMismatch: ++c.frame_mismatch; break;
    case ConversionStatus::OrientationUnavailable: ++c.orientation_unavailable; break;
    case ConversionStatus::InvalidQuaternion: ++c.invalid_quaternion; break;
    case ConversionStatus::NonFinite: ++c.non_finite; break;
  }
  if (r.message_covariance_used) {
    ++c.message_covariance_used;
  }
  if (r.message_covariance_fallback) {
    ++c.message_covariance_fallback;
  }
  if (!r.ok()) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Rejected sensor message: %s (total conversion rejects: %lu)",
      to_string(r.status),
      static_cast<unsigned long>(counters_.total_conversion_rejected()));
  }
}

void NamNode::submit_observation(
  const TimestampedNavigationMeasurement & m, ModalityCounters & c)
{
  if (clock_fault_.load()) {
    ++c.clock_fault_rejected;
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Sensor rejected: NAM clock fault latched after a backward clock jump");
    return;
  }
  const LifecycleSubmitResult r = lifecycle_->submit(m);
  if (r.status == LifecycleSubmitStatus::BufferRejected) {
    switch (r.buffer_status) {
      case BufferAdmitStatus::Duplicate: ++c.buffer_duplicate; break;
      case BufferAdmitStatus::Late: ++c.buffer_late; break;
      case BufferAdmitStatus::Overflow: ++c.buffer_overflow; break;
      default: ++c.buffer_other; break;
    }
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Observation rejected by buffer (duplicate/late/overflow/other: "
      "%lu/%lu/%lu/%lu on this modality)",
      static_cast<unsigned long>(c.buffer_duplicate),
      static_cast<unsigned long>(c.buffer_late),
      static_cast<unsigned long>(c.buffer_overflow),
      static_cast<unsigned long>(c.buffer_other));
    return;
  }
  ++c.submitted;
  after_committed_change();
}

void NamNode::handle_imu(const sensor_msgs::msg::Imu & msg)
{
  ++counters_.attitude.received;
  TimestampedAttitude m;
  const ConversionResult r = attitude_from_imu(msg, config_, adapter_, m);
  note_conversion(r, counters_.attitude);
  if (r.ok()) {
    submit_observation(m, counters_.attitude);
  }
}

void NamNode::handle_position_xy(const geometry_msgs::msg::PointStamped & msg)
{
  ++counters_.position_xy.received;
  TimestampedPositionXy m;
  const ConversionResult r = position_xy_from_point(msg, config_, adapter_, m);
  note_conversion(r, counters_.position_xy);
  if (r.ok()) {
    submit_observation(m, counters_.position_xy);
  }
}

void NamNode::handle_position_xyz(const geometry_msgs::msg::PointStamped & msg)
{
  ++counters_.position_xyz.received;
  TimestampedPositionXyz m;
  const ConversionResult r = position_xyz_from_point(msg, config_, adapter_, m);
  note_conversion(r, counters_.position_xyz);
  if (r.ok()) {
    submit_observation(m, counters_.position_xyz);
  }
}

void NamNode::handle_altitude_point(const geometry_msgs::msg::PointStamped & msg)
{
  ++counters_.altitude.received;
  TimestampedAltitude m;
  const ConversionResult r = altitude_from_point(msg, config_, adapter_, m);
  note_conversion(r, counters_.altitude);
  if (r.ok()) {
    submit_observation(m, counters_.altitude);
  }
}

#ifdef NAM_HAVE_MAVROS
void NamNode::handle_altitude_mavros(const mavros_msgs::msg::Altitude & msg)
{
  ++counters_.altitude.received;
  TimestampedAltitude m;
  const ConversionResult r = altitude_from_mavros(msg, config_, adapter_, m);
  note_conversion(r, counters_.altitude);
  if (r.ok()) {
    submit_observation(m, counters_.altitude);
  }
}
#endif

void NamNode::handle_velocity_world(
  const geometry_msgs::msg::TwistWithCovarianceStamped & msg)
{
  ++counters_.velocity.received;
  TimestampedVelocityWorld m;
  const ConversionResult r = velocity_world_from_twist(msg, config_, adapter_, m);
  note_conversion(r, counters_.velocity);
  if (r.ok()) {
    submit_observation(m, counters_.velocity);
  }
}

std::uint64_t NamNode::accepted_revision() const
{
  const auto & d = lifecycle_->processor().diagnostics();
  return d.accepted_attitude + d.accepted_pos_xy + d.accepted_pos_xyz +
         d.accepted_altitude + d.accepted_velocity;
}

void NamNode::after_committed_change()
{
  publish_lifecycle_state_if_changed();
  publish_odometry_if_changed();
  // Throttled scheduling diagnostics for regression campaigns (A3.6a.2).
  if (lifecycle_->is_initialized()) {
    const auto ld = lifecycle_->diagnostics();
    const auto & cd = ld.estimator_cycle;
    const auto & pd = lifecycle_->processor().diagnostics();
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "NAM_SCHED cycles=%llu empty=%llu att_sel=%llu xy_sel=%llu alt_sel=%llu "
      "xyz_sel=%llu superseded=%llu late=%llu acq_pred=%llu tail_pred=%llu "
      "cam_in_cycle=%llu priors_ok=%llu proc_pred=%llu sum_dt=%.6f sum_dt2=%.6f "
      "rep_mod_viol=%llu vis_sel=%llu vis_corr=%llu vis_lm=%llu cam_commit=%llu "
      "vis_empty=%llu map_aware=%llu",
      static_cast<unsigned long long>(cd.cycles_completed),
      static_cast<unsigned long long>(cd.empty_cycles),
      static_cast<unsigned long long>(cd.selected_attitude),
      static_cast<unsigned long long>(cd.selected_horizontal_position),
      static_cast<unsigned long long>(cd.selected_altitude),
      static_cast<unsigned long long>(cd.selected_position_xyz),
      static_cast<unsigned long long>(cd.superseded),
      static_cast<unsigned long long>(cd.late_discarded),
      static_cast<unsigned long long>(cd.acquisition_alignment_predictions),
      static_cast<unsigned long long>(cd.tail_predictions),
      static_cast<unsigned long long>(cd.camera_events_in_cycles),
      static_cast<unsigned long long>(ld.camera_prior.priors_ok),
      static_cast<unsigned long long>(pd.successful_predictions),
      cd.sum_predict_dt_s, cd.sum_predict_dt2_s2,
      static_cast<unsigned long long>(cd.repeated_modality_violations),
      static_cast<unsigned long long>(cd.selected_visual_frame),
      static_cast<unsigned long long>(cd.visual_frames_corrected),
      static_cast<unsigned long long>(cd.visual_landmark_corrections),
      static_cast<unsigned long long>(cd.camera_time_commits),
      static_cast<unsigned long long>(cd.visual_empty_opportunities),
      static_cast<unsigned long long>(counters_.map_aware_frames_processed));
  }
}

void NamNode::publish_lifecycle_state_if_changed(bool force)
{
  const auto s = static_cast<std::uint8_t>(lifecycle_->phase());
  if (!force && have_published_state_ && s == last_pub_state_) {
    return;
  }
  std_msgs::msg::UInt8 msg;
  msg.data = s;
  pub_state_->publish(msg);
  have_published_state_ = true;
  last_pub_state_ = s;
}

// Publish only after a committed estimator change: initialization itself, or
// an accepted correction / advanced estimator clock. Buffered (not yet
// finalized) observations do not change the estimate and publish nothing.
void NamNode::publish_odometry_if_changed()
{
  if (!lifecycle_->is_initialized()) {
    return;
  }
  const Timestamp t_est = lifecycle_->estimator_timestamp();
  const std::uint64_t rev = accepted_revision();
  if (have_published_odom_ && t_est == last_pub_estimator_stamp_ &&
    rev == last_pub_revision_)
  {
    return;
  }
  nav_msgs::msg::Odometry msg;
  if (!navigation_state_to_odometry(
      lifecycle_->state(), lifecycle_->covariance(), t_est, frames_, msg))
  {
    ++counters_.odometry_conversion_failures;
    RCLCPP_ERROR_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Failed to convert navigation state to odometry (state/covariance invalid)");
    return;
  }
  pub_odom_->publish(msg);
  publish_path_and_landmarks(msg);
  ++counters_.odometry_published;
  have_published_odom_ = true;
  last_pub_estimator_stamp_ = t_est;
  last_pub_revision_ = rev;
}

void NamNode::publish_path_and_landmarks(const nav_msgs::msg::Odometry & odom)
{
  if (pub_path_) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header = odom.header;
    ps.pose = odom.pose.pose;
    path_msg_.header = odom.header;
    path_msg_.poses.push_back(ps);
    const int cap = std::max(1, adapter_.path_max_poses);
    while (static_cast<int>(path_msg_.poses.size()) > cap) {
      path_msg_.poses.erase(path_msg_.poses.begin());
    }
    pub_path_->publish(path_msg_);
  }

  if (!pub_landmarks_) {
    return;
  }
  const auto & filt = lifecycle_->processor().filter();
  std::vector<float> xyz;
  xyz.reserve(filt.landmark_count() * 3);
  for (const LandmarkSlot & slot : filt.landmark_slots()) {
    const auto pos = filt.landmark_position(slot.id);
    if (!pos) {
      continue;
    }
    if (!std::isfinite((*pos)(0)) || !std::isfinite((*pos)(1)) ||
        !std::isfinite((*pos)(2)))
    {
      continue;
    }
    xyz.push_back(static_cast<float>((*pos)(0)));
    xyz.push_back(static_cast<float>((*pos)(1)));
    xyz.push_back(static_cast<float>((*pos)(2)));
  }

  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header = odom.header;
  cloud.height = 1;
  cloud.width = static_cast<std::uint32_t>(xyz.size() / 3);
  cloud.is_bigendian = false;
  cloud.is_dense = true;
  cloud.point_step = 12;
  cloud.row_step = cloud.point_step * cloud.width;
  sensor_msgs::msg::PointField fx;
  fx.name = "x";
  fx.offset = 0;
  fx.datatype = sensor_msgs::msg::PointField::FLOAT32;
  fx.count = 1;
  sensor_msgs::msg::PointField fy = fx;
  fy.name = "y";
  fy.offset = 4;
  sensor_msgs::msg::PointField fz = fx;
  fz.name = "z";
  fz.offset = 8;
  cloud.fields = {fx, fy, fz};
  cloud.data.resize(cloud.row_step);
  if (!xyz.empty()) {
    std::memcpy(cloud.data.data(), xyz.data(), xyz.size() * sizeof(float));
  }
  pub_landmarks_->publish(cloud);
}

void NamNode::on_enable(
  const std_srvs::srv::SetBool::Request::SharedPtr request,
  std_srvs::srv::SetBool::Response::SharedPtr response)
{
  ++counters_.enable_requests;
  if (!request->data) {
    ++counters_.unsupported_disable_requests;
    response->success = false;
    response->message =
      "unsupported: NAM has no disable/reset in this slice (restart the node)";
    return;
  }
  if (clock_fault_.load()) {
    response->success = false;
    response->message = "rejected: clock fault latched (backward clock jump)";
    return;
  }

  const LifecycleActivationResult r = lifecycle_->request_activation();
  switch (r.status) {
    case ActivationRequestStatus::AcceptedPending:
      response->success = true;
      response->message =
        std::string("accepted: activation pending (") + phase_name(r.phase) +
        "); initialization will commit when a finalized epoch has enough history";
      break;
    case ActivationRequestStatus::InitializedNow:
      response->success = true;
      response->message = "initialized now";
      break;
    case ActivationRequestStatus::AlreadyInitialized:
      response->success = true;
      response->message = "already initialized";
      break;
    case ActivationRequestStatus::InvalidConfig:
      response->success = false;
      response->message = "failed: invalid configuration";
      break;
    case ActivationRequestStatus::Failed:
      response->success = false;
      response->message = "failed: activation error";
      break;
  }
  RCLCPP_INFO(get_logger(), "enable(true): %s", response->message.c_str());
  after_committed_change();
}

void NamNode::on_diagnostic_inject(
  const std_srvs::srv::Trigger::Request::SharedPtr /*request*/,
  std_srvs::srv::Trigger::Response::SharedPtr response)
{
  // NAM-A3.7 Gate A: one-shot diagnostic Cartesian map seed for mapping
  // validation. Not a production initialization path (deferred to NAM-A4).
  if (diagnostic_inject_done_) {
    response->success = false;
    response->message = "rejected: diagnostic inject already performed";
    return;
  }
  if (!adapter_.visual_frontend_enable ||
      !config_.feature_management.Feature_frontend_enable)
  {
    response->success = false;
    response->message = "rejected: visual/feature frontend disabled";
    return;
  }
  if (!lifecycle_->is_initialized()) {
    response->success = false;
    response->message = "rejected: estimator not initialized";
    return;
  }
  if (!have_last_processed_frame_ || last_processed_frame_.gray.empty()) {
    response->success = false;
    response->message = "rejected: no processed camera frame yet";
    return;
  }
  const CameraModelConfig * cam = lifecycle_->active_camera_model();
  if (cam == nullptr && cal_life_.state == CalibrationLifecycleState::Valid) {
    cam = &cal_life_.calibration;
  }
  if (cam == nullptr || !validate_camera_model(*cam)) {
    response->success = false;
    response->message = "rejected: no valid camera model";
    return;
  }
  if (lifecycle_->processor().filter().landmark_count() > 0) {
    response->success = false;
    response->message = "rejected: map already nonempty";
    return;
  }

  CameraPose pose;
  if (!compute_camera_pose(lifecycle_->state(), *cam, pose)) {
    response->success = false;
    response->message = "rejected: camera pose failed";
    return;
  }

  const double alt = std::abs(lifecycle_->state().position_world()(2));
  const double depth = std::clamp(alt > 1.0 ? alt : 15.0, 8.0, 40.0);

  // Camera-frame grid (metres) at fixed depth — in FOV for nadir payload.
  const std::vector<arma::vec::fixed<3>> m_C_truth = {
    arma::vec::fixed<3>({-1.8, -1.0, depth}),
    arma::vec::fixed<3>({1.8, -1.0, depth}),
    arma::vec::fixed<3>({-1.8, 1.0, depth}),
    arma::vec::fixed<3>({1.8, 1.0, depth}),
    arma::vec::fixed<3>({0.0, 0.0, depth}),
  };
  const std::vector<arma::vec::fixed<3>> biases = {
    arma::vec::fixed<3>({0.55, -0.40, 0.45}),
    arma::vec::fixed<3>({-0.50, 0.48, -0.35}),
    arma::vec::fixed<3>({0.42, 0.55, 0.38}),
    arma::vec::fixed<3>({-0.35, -0.52, 0.50}),
    arma::vec::fixed<3>({0.30, 0.25, -0.40}),
  };

  auto & filt = lifecycle_->processor_mutable().filter_mutable();
  auto & reg = visual_fe_.registry();
  const Timestamp stamp = last_processed_frame_.acquisition_stamp;
  const std::uint64_t gen = last_processed_frame_.calibration_generation;
  const std::string optical =
    last_processed_frame_.optical_frame.empty() ? cam->optical_frame
                                                : last_processed_frame_.optical_frame;

  // Optional GFTT for seeding on actual image texture near projections.
  std::vector<cv::Point2f> gftt;
  {
    std::vector<cv::Point2f> corners;
    cv::goodFeaturesToTrack(
      last_processed_frame_.gray, corners, 200, 0.01, 8.0);
    gftt = std::move(corners);
  }

  std::ostringstream msg;
  msg << "injected";
  int accepted = 0;
  for (std::size_t i = 0; i < m_C_truth.size(); ++i) {
    const LandmarkId lid = static_cast<LandmarkId>(9001 + i);
    const arma::vec::fixed<3> m_W =
      pose.p_WC + pose.R_WC * m_C_truth[i];
    const arma::vec::fixed<3> m_init = m_W + biases[i];

    LandmarkProjection proj;
    if (!project_camera_point(
          m_C_truth[i], cam->intrinsics, cam->min_depth_m, proj) ||
        proj.status != ProjectionStatus::ValidInsideImage)
    {
      msg << " skip_proj=" << lid;
      continue;
    }

    double u = proj.pixel(0);
    double v = proj.pixel(1);
    // Snap to nearest GFTT within 12 px when available (image-derived seed).
    if (!gftt.empty()) {
      double best = 12.0 * 12.0;
      int best_i = -1;
      for (int k = 0; k < static_cast<int>(gftt.size()); ++k) {
        const double du = static_cast<double>(gftt[k].x) - u;
        const double dv = static_cast<double>(gftt[k].y) - v;
        const double d2 = du * du + dv * dv;
        if (d2 < best) {
          best = d2;
          best_i = k;
        }
      }
      if (best_i >= 0) {
        u = static_cast<double>(gftt[best_i].x);
        v = static_cast<double>(gftt[best_i].y);
      }
    }

    const arma::uword D = filt.augmented_state().n_elem;
    const arma::mat C = arma::zeros(D, 3);
    const arma::mat P_lm = arma::eye(3, 3) * 0.25;
    const auto ar = filt.augment_landmark(lid, m_init, C, P_lm);
    if (ar.status != LandmarkAugmentStatus::Accepted) {
      msg << " aug_fail=" << lid;
      continue;
    }

    visual::DetectedFeature df;
    df.u = u;
    df.v = v;
    df.response = 1.f;
    const auto tids = reg.admit_detections({df}, stamp, gen, optical);
    if (tids.empty()) {
      msg << " admit_fail=" << lid;
      continue;
    }
    const auto as =
      reg.associate_candidate_to_landmark(tids[0], lid, true);
    if (as != visual::AssociateStatus::Ok) {
      msg << " assoc_fail=" << lid;
      continue;
    }
    ++accepted;
    msg << " lm" << lid << "@(" << u << "," << v << ")";
  }

  if (accepted == 0) {
    response->success = false;
    response->message = "failed: no landmarks accepted (" + msg.str() + ")";
    return;
  }
  diagnostic_inject_done_ = true;
  response->success = true;
  response->message = msg.str() + " count=" + std::to_string(accepted);
  RCLCPP_INFO(get_logger(), "diagnostic_inject: %s", response->message.c_str());
}

}  // namespace nam
