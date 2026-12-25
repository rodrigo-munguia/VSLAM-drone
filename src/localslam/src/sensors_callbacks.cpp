#include "localslam_component.hpp"
#include "ekf_quat_ingress.hpp"
#include "sensor_conversions.hpp"
#include <armadillo>
#include "range_frame_association.hpp"
#include "camera_calibration.hpp"
#include "pressure_altitude.hpp"
#include "visual_profile.hpp"
#include "time_diag.hpp"
#include "meas_time_config.hpp"
#include <chrono>

#include "rclcpp/rclcpp.hpp"
#include "localslam_types.hpp"
#include "sensor_msgs/image_encodings.hpp"
#include <cmath>
#include <limits>
#include <mutex>
#include <algorithm>
#include <unordered_set>
#if __has_include(<cv_bridge/cv_bridge.hpp>)
#include <cv_bridge/cv_bridge.hpp>
#else
#include <cv_bridge/cv_bridge.h>
#endif

using namespace std;

namespace localslam
{

namespace
{

void apply_range_frame_association_on_take(
  DATA & dat,
  RangeFrameAssociationState & assoc,
  const MeasurementSelectionConfig & cfg)
{
  if (dat.data_type == "alt") {
    note_altitude_for_fallback(assoc, dat.alt.altitude);
  } else if (dat.data_type == "range") {
    const long int time_ms =
      dat.range.time != 0 ? dat.range.time : dat.time;
    if (!note_downward_range(
          assoc, dat.range.range, time_ms,
          cfg.range_assoc_min_m, cfg.range_assoc_max_m))
    {
      dat.data_type = "null";
      if (time_diag::enabled()) {
        time_diag::record_measurement_rejected("range", "assoc_gate");
      }
    }
  } else if (dat.data_type == "frame") {
    const long int frame_ms =
      dat.frame.time != 0 ? dat.frame.time : dat.time;
    dat.frame.range_type = associate_depth_to_frame(
      assoc, dat.frame.range, frame_ms, cfg.range_allow_altitude_fallback);
    if (time_diag::enabled()) {
      const long int range_ms = assoc.last_range_time;
      const long int delta_ms = frame_ms - range_ms;
      time_diag::record_range_image_assoc_delta_ms(delta_ms, assoc.range_available);
      if (assoc.range_available &&
          std::llabs(delta_ms) > kAltFallbackDtMs)
      {
        time_diag::record_range_image_stale_reuse_diag();
      }
      time_diag::record_meas_b3_frame_consumed();
    }
  }

  if (time_diag::enabled() && !dat.data_type.empty() && dat.data_type != "null") {
    const TimestampNs acqu = data_acquisition_time(dat);
    time_diag::record_measurement_consumed(
      dat.data_type.c_str(), acqu.to_ms(), 0, 0, false, 0);
  }
}

}  // namespace

void EKFslam::enqueue_observation(const DATA & dat)
{
  if (time_diag::enabled()) {
    time_diag::record_measurement_received(dat.data_type.c_str());
  }

  // Mode 1: capture attitude before disabled-estimator ingress rejection.
  maybe_record_attitude_history(dat);

  if (uses_timestamp_driven_ingress()) {
    bool worker_running = false;
    {
      std::lock_guard<std::mutex> run_lock(mutex_ekf_run);
      worker_running = ekf_steps_loop_run;
    }
    if (!worker_running) {
      if (time_diag::enabled()) {
        time_diag::record_meas_b3_pre_enable_drop(dat.data_type.c_str());
      }
      return;
    }
    // Bounded retention + admit-side attitude decimation; worker selects latest eligible later.
    std::lock_guard<std::mutex> lock(mutex_dat);
    pending_latest_slots_.admit(dat, meas_selection_cfg_);
    return;
  }

  DATA local = dat;
  std::lock_guard<std::mutex> lock(mutex_dat);
  ManageBuffer(local);
}

void EKFslam::Alt_callback(const interfaces::msg::Alt & msg)
{
  DATA dat;
  dat.data_type = "alt";
  dat.alt.altitude = msg.altitude;
  const TimestampNs t = TimestampNs::FromMs(msg.time);
  assign_acquisition_time(dat.alt.time, dat.alt.time_ns, t);
  assign_acquisition_time(dat.time, dat.time_ns, t);
  enqueue_observation(dat);
}

void EKFslam::Att_callback(const interfaces::msg::Att & msg)
{
  DATA dat;
  dat.data_type = "attitude";
  dat.att.roll = msg.roll;
  dat.att.pitch = msg.pitch;
  dat.att.yaw = msg.yaw;
  const TimestampNs t = TimestampNs::FromMs(msg.time);
  assign_acquisition_time(dat.att.time, dat.att.time_ns, t);
  assign_acquisition_time(dat.time, dat.time_ns, t);
  enqueue_observation(dat);
}

void EKFslam::Gps_callback(const interfaces::msg::Gps & msg)
{
  DATA dat;
  dat.data_type = "gps";
  dat.gps.lat = msg.lat;
  dat.gps.lon = msg.lon;
  dat.gps.alt = msg.alt;
  dat.gps.sat = msg.sat;
  const TimestampNs t = TimestampNs::FromMs(msg.time);
  assign_acquisition_time(dat.gps.time, dat.gps.time_ns, t);
  assign_acquisition_time(dat.time, dat.time_ns, t);
  enqueue_observation(dat);
}

void EKFslam::ExternalXy_callback(const geometry_msgs::msg::PointStamped & msg)
{
  const double x_n = msg.point.x;
  const double y_n = msg.point.y;
  // Z is intentionally ignored (not an external altitude observation).
  if (!std::isfinite(x_n) || !std::isfinite(y_n)) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "External XY rejected: non-finite x/y");
    return;
  }

  TimestampNs t;
  if (msg.header.stamp.sec != 0 || msg.header.stamp.nanosec != 0) {
    t.ns = static_cast<int64_t>(msg.header.stamp.sec) * 1000000000LL +
           static_cast<int64_t>(msg.header.stamp.nanosec);
    t.valid = t.ns > 0;
  }
  if (!t.valid) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "External XY rejected: missing acquisition stamp");
    return;
  }

  // Pre-enable history for Mode 2 only; Modes 0/1 do not maintain this buffer.
  maybe_record_external_xy_history(x_n, y_n, t.ns);

  if (!initialization_mode_uses_external_xy_history()) {
    return;
  }
  ++external_xy_received_count_;
  DATA dat;
  dat.data_type = "pos_xy";
  dat.pos_xy.x = x_n;
  dat.pos_xy.y = y_n;
  assign_acquisition_time(dat.pos_xy.time, dat.pos_xy.time_ns, t);
  assign_acquisition_time(dat.time, dat.time_ns, t);
  // Mode 2: enqueue for delayed-horizon; EKF enforces aiding/cutoff.
  enqueue_observation(dat);
}

void EKFslam::Range_callback(const interfaces::msg::Range & msg)
{
  DATA dat;
  dat.data_type = "range";
  dat.range.range = msg.range;
  dat.range.volt = msg.volt;
  const TimestampNs t = TimestampNs::FromMs(msg.time);
  assign_acquisition_time(dat.range.time, dat.range.time_ns, t);
  assign_acquisition_time(dat.time, dat.time_ns, t);
  enqueue_observation(dat);
}

void EKFslam::Frame_callback(const interfaces::msg::Frame & msg)
{
  // A8: legacy Frame path still respects camera_info gating (no YAML merge).
  if (PAR.Calibration_source == "camera_info" && !visual_calibration_ready()) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 2000,
      "Ignoring legacy Frame_topic until CameraInfo calibration is ready");
    return;
  }

  DATA dat;
  dat.data_type = "frame";

  cv_bridge::CvImagePtr cv_ptr;
  cv_ptr = cv_bridge::toCvCopy(msg.img, sensor_msgs::image_encodings::MONO8);
  dat.frame.image = cv_ptr->image;
  dat.frame.range = -1;
  const TimestampNs t = TimestampNs::FromMs(msg.time);
  assign_acquisition_time(dat.frame.time, dat.frame.time_ns, t);
  assign_acquisition_time(dat.time, dat.time_ns, t);
  enqueue_observation(dat);
}

void EKFslam::Speed_callback(const interfaces::msg::Spd & msg)
{
  DATA dat;
  dat.data_type = "speed";
  dat.spd.speedX = msg.speed_x;
  dat.spd.speedY = msg.speed_y;
  dat.spd.speedZ = msg.speed_z;
  const TimestampNs t = TimestampNs::FromMs(msg.time);
  assign_acquisition_time(dat.spd.time, dat.spd.time_ns, t);
  assign_acquisition_time(dat.time, dat.time_ns, t);
  enqueue_observation(dat);
}

void EKFslam::OdoDiff_callback(const interfaces::msg::Ododiff &msg)
{
  DATA dat;
  dat.data_type = "odometry_diff";
  dat.odod.TicksLeft = msg.ticks_left;
  dat.odod.TicksRight = msg.ticks_right;
  const TimestampNs t = TimestampNs::FromMs(msg.time);
  assign_acquisition_time(dat.odod.time, dat.odod.time_ns, t);
  assign_acquisition_time(dat.time, dat.time_ns, t);
  enqueue_observation(dat);
}

void EKFslam::OdoVW_callback(const interfaces::msg::Odovw &msg)
{
  DATA dat;
  dat.data_type = "odometry_vw";
  dat.odov.angular_vel = msg.angular_vel;
  dat.odov.linear_vel = msg.linear_vel;
  const TimestampNs t = TimestampNs::FromMs(msg.time);
  assign_acquisition_time(dat.odov.time, dat.odov.time_ns, t);
  assign_acquisition_time(dat.time, dat.time_ns, t);
  enqueue_observation(dat);
}

void EKFslam::Rangetobase_callback(const interfaces::msg::Rangetobase &msg)
{
  DATA dat;
  dat.data_type = "rangetobase";
  dat.rangetobase.range = msg.range;
  const TimestampNs t = TimestampNs::FromMs(msg.time);
  assign_acquisition_time(dat.rangetobase.time, dat.rangetobase.time_ns, t);
  assign_acquisition_time(dat.time, dat.time_ns, t);
  enqueue_observation(dat);
}

//------------------------------------------------------------------
// Standard ROS inputs (A1) — convert then enqueue same DATA types
//------------------------------------------------------------------

void EKFslam::Image_std_callback(const sensor_msgs::msg::Image & msg)
{
  handle_visual_image(msg);
}

bool EKFslam::visual_calibration_ready() const
{
  if (PAR.Calibration_source == "yaml") {
    return true;
  }
  return calibration_ready_;
}

void EKFslam::apply_intrinsics_to_parameters(const camera_cal::Intrinsics & intr)
{
  PAR.Mono_cam_img_cols = intr.width;
  PAR.Mono_cam_img_rows = intr.height;
  PAR.Mono_cam_fc_u = intr.fc_u;
  PAR.Mono_cam_fc_v = intr.fc_v;
  PAR.Mono_cam_cc_u = intr.cc_u;
  PAR.Mono_cam_cc_v = intr.cc_v;
  PAR.Mono_cam_alpha_c = intr.alpha_c;
  PAR.Mono_cam_distortions = intr.distortions;
  if (PAR.Mono_cam_distortions.size() < 5) {
    PAR.Mono_cam_distortions.resize(5, 0.0);
  }
}

void EKFslam::handle_visual_image(const sensor_msgs::msg::Image & msg)
{
  ++diag_frames_callback_rx_;
  if (PAR.Calibration_source == "camera_info" && !visual_calibration_ready()) {
    std::lock_guard<std::mutex> lock(mutex_cal_);
    const int bound = std::max(1, PAR.Camera_info_waiting_image_bound);
    waiting_images_.push_back(msg);
    while (static_cast<int>(waiting_images_.size()) > bound) {
      waiting_images_.pop_front();
      ++waiting_images_dropped_;
    }
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 2000,
      "Waiting for CameraInfo; holding %zu image(s) (dropped_total=%zu)",
      waiting_images_.size(), waiting_images_dropped_);
    return;
  }

  if (PAR.Calibration_source == "camera_info") {
    std::lock_guard<std::mutex> lock(mutex_cal_);
    if (!msg.header.frame_id.empty() && !applied_intrinsics_.optical_frame.empty() &&
      msg.header.frame_id != applied_intrinsics_.optical_frame)
    {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "Rejecting image frame_id='%s' (CameraInfo optical frame='%s')",
        msg.header.frame_id.c_str(), applied_intrinsics_.optical_frame.c_str());
      return;
    }
    if (!PAR.Camera_info_expected_frame_id.empty() &&
      msg.header.frame_id != PAR.Camera_info_expected_frame_id)
    {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "Rejecting image frame_id='%s' (expected '%s')",
        msg.header.frame_id.c_str(), PAR.Camera_info_expected_frame_id.c_str());
      return;
    }
    if (static_cast<int>(msg.width) != applied_intrinsics_.width ||
      static_cast<int>(msg.height) != applied_intrinsics_.height)
    {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "Rejecting image %ux%u (calibration %dx%d)",
        msg.width, msg.height,
        applied_intrinsics_.width, applied_intrinsics_.height);
      return;
    }
  } else if (msg.width > 0 && msg.height > 0 &&
    (static_cast<int>(msg.width) != PAR.Mono_cam_img_cols ||
     static_cast<int>(msg.height) != PAR.Mono_cam_img_rows))
  {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "Image size %ux%u differs from YAML Mono_cam_img %dx%d",
      msg.width, msg.height, PAR.Mono_cam_img_cols, PAR.Mono_cam_img_rows);
  }

  DATA dat;
  dat.data_type = "frame";
  {
    const TimestampNs t = TimestampNs::FromRos(msg.header.stamp);
    assign_acquisition_time(dat.frame.time, dat.frame.time_ns, t);
    assign_acquisition_time(dat.time, dat.time_ns, t);
  }
  dat.frame.range = -1;
  dat.frame.range_type = "";

  try {
    using clock = std::chrono::steady_clock;
    const bool prof = localslam::visual_profile::enabled();
    const auto t_conv = clock::now();
    cv_bridge::CvImageConstPtr cv_ptr;
    if (msg.encoding == sensor_msgs::image_encodings::MONO8 ||
        msg.encoding == "8UC1")
    {
      cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::MONO8);
    } else {
      cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::MONO8);
    }
    dat.frame.image = cv_ptr->image;
    if (prof) {
      localslam::visual_profile::write_convert_row(
        localslam::visual_profile::ms_since(t_conv),
        static_cast<int>(msg.width), static_cast<int>(msg.height));
    }
  } catch (const cv_bridge::Exception & e) {
    RCLCPP_WARN(this->get_logger(), "Image conversion failed: %s", e.what());
    return;
  }
  enqueue_observation(dat);
}

void EKFslam::flush_waiting_images()
{
  std::deque<sensor_msgs::msg::Image> pending;
  {
    std::lock_guard<std::mutex> lock(mutex_cal_);
    pending.swap(waiting_images_);
  }
  for (const auto & img : pending) {
    handle_visual_image(img);
  }
}

void EKFslam::CameraInfo_callback(const sensor_msgs::msg::CameraInfo & msg)
{
  if (PAR.Calibration_source != "camera_info") {
    return;
  }

  const auto mapped = camera_cal::map_camera_info(msg, PAR.Camera_info_image_path);
  if (!mapped.ok) {
    RCLCPP_ERROR_THROTTLE(
      this->get_logger(), *this->get_clock(), 2000,
      "Rejecting CameraInfo: %s", mapped.error.c_str());
    return;
  }
  if (!PAR.Camera_info_expected_frame_id.empty() &&
    msg.header.frame_id != PAR.Camera_info_expected_frame_id)
  {
    RCLCPP_ERROR_THROTTLE(
      this->get_logger(), *this->get_clock(), 2000,
      "Rejecting CameraInfo frame_id='%s' (expected '%s')",
      msg.header.frame_id.c_str(), PAR.Camera_info_expected_frame_id.c_str());
    return;
  }

  bool should_flush = false;
  {
    std::lock_guard<std::mutex> lock(mutex_cal_);
    if (calibration_ready_ &&
      camera_cal::intrinsics_equal(applied_intrinsics_, mapped.intrinsics))
    {
      return;
    }

    if (calibration_ready_ && !allow_new_geometry_after_reset_) {
      if (!camera_cal::intrinsics_equal(applied_intrinsics_, mapped.intrinsics)) {
        RCLCPP_ERROR_THROTTLE(
          this->get_logger(), *this->get_clock(), 2000,
          "Ignoring changed CameraInfo while estimator is active; "
          "call ~/reset before applying new geometry");
      }
      return;
    }

    applied_intrinsics_ = mapped.intrinsics;
    apply_intrinsics_to_parameters(applied_intrinsics_);
    calibration_ready_ = true;
    camera_cal_pending_apply_ = true;
    allow_new_geometry_after_reset_ = false;
    should_flush = true;
    RCLCPP_INFO(
      this->get_logger(),
      "CameraInfo applied (%s): %dx%d fc=(%.3f,%.3f) cc=(%.3f,%.3f) alpha=%.6f "
      "D=[%.6f,%.6f,0,0,0] frame='%s'",
      PAR.Camera_info_image_path.c_str(),
      applied_intrinsics_.width, applied_intrinsics_.height,
      applied_intrinsics_.fc_u, applied_intrinsics_.fc_v,
      applied_intrinsics_.cc_u, applied_intrinsics_.cc_v,
      applied_intrinsics_.alpha_c,
      applied_intrinsics_.distortions[0], applied_intrinsics_.distortions[1],
      applied_intrinsics_.optical_frame.c_str());
  }
  if (should_flush) {
    flush_waiting_images();
  }
}

void EKFslam::Imu_std_callback(const sensor_msgs::msg::Imu & msg)
{
  conversions::AttObs att;
  if (!conversions::imu_to_internal_att(msg, att)) {
    if (time_diag::enabled()) {
      time_diag::record_measurement_rejected("attitude", "imu_orientation");
    }
    return;
  }
  DATA dat;
  dat.data_type = "attitude";
  dat.att.roll = att.roll;
  dat.att.pitch = att.pitch;
  dat.att.yaw = att.yaw;
  // Always attempt quat-native ingress so Mode 1/2 history and quaternion
  // estimation can use it; Euler path ignores has_quat.
  {
    arma::vec::fixed<4> q_n2b;
    if (imu_to_nav_to_body_quaternion(msg, q_n2b)) {
      dat.att.qw = static_cast<float>(q_n2b(0));
      dat.att.qx = static_cast<float>(q_n2b(1));
      dat.att.qy = static_cast<float>(q_n2b(2));
      dat.att.qz = static_cast<float>(q_n2b(3));
      dat.att.has_quat = true;
    }
  }
  assign_acquisition_time(dat.att.time, dat.att.time_ns, att.time_ns);
  assign_acquisition_time(dat.time, dat.time_ns, att.time_ns);
  enqueue_observation(dat);
}

void EKFslam::BodyVelocity_std_callback(
  const geometry_msgs::msg::TwistWithCovarianceStamped & msg)
{
  conversions::SpdObs spd;
  if (!conversions::body_twist_to_internal_spd(msg, spd)) {
    return;
  }
  DATA dat;
  dat.data_type = "speed";
  dat.spd.speedX = spd.speedX;
  dat.spd.speedY = spd.speedY;
  dat.spd.speedZ = spd.speedZ;
  assign_acquisition_time(dat.spd.time, dat.spd.time_ns, spd.time_ns);
  assign_acquisition_time(dat.time, dat.time_ns, spd.time_ns);
  enqueue_observation(dat);
}

void EKFslam::DownwardRange_std_callback(const sensor_msgs::msg::Range & msg)
{
  // Match legacy Range_callback: enqueue finite samples; getData applies the
  // (.4, 6) m gate used for landmark depth association.
  if (!std::isfinite(msg.range)) {
    return;
  }
  if (msg.min_range < msg.max_range) {
    if (msg.range < msg.min_range || msg.range > msg.max_range) {
      // Still enqueue so getData can mark null, matching out-of-gate handling.
    }
  }
  DATA dat;
  dat.data_type = "range";
  dat.range.range = msg.range;
  dat.range.volt = 0.0;
  {
    const TimestampNs t = TimestampNs::FromRos(msg.header.stamp);
    assign_acquisition_time(dat.range.time, dat.range.time_ns, t);
    assign_acquisition_time(dat.time, dat.time_ns, t);
  }
  enqueue_observation(dat);
}

void EKFslam::Altitude_std_callback(const mavros_msgs::msg::Altitude & msg)
{
  // Exclusive with FluidPressure (subscription plan). Same enqueue path.
  conversions::AltObs alt;
  if (!conversions::mavros_relative_to_internal_alt(msg, alt)) {
    RCLCPP_DEBUG_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "Rejecting non-finite mavros Altitude.relative");
    return;
  }
  DATA dat;
  dat.data_type = "alt";
  dat.alt.altitude = alt.altitude;
  assign_acquisition_time(dat.alt.time, dat.alt.time_ns, alt.time_ns);
  assign_acquisition_time(dat.time, dat.time_ns, alt.time_ns);
  enqueue_observation(dat);
}

void EKFslam::FluidPressure_std_callback(
  const sensor_msgs::msg::FluidPressure & msg)
{
  // Convert outside the EKF update. variance (Pa²) is ignored by design.
  const auto converted = pressure_converter_.convert(msg);
  if (!converted.ok) {
    // Bound/discard rejected samples (do not accumulate indefinitely).
    std::lock_guard<std::mutex> lock(mutex_pressure_wait_);
    const int bound = std::max(1, PAR.Pressure_waiting_bound);
    waiting_pressures_.push_back(msg);
    while (static_cast<int>(waiting_pressures_.size()) > bound) {
      waiting_pressures_.pop_front();
      ++waiting_pressures_dropped_;
    }
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 2000,
      "Rejecting FluidPressure: %s (held_reject=%zu dropped_total=%zu)",
      converted.error.c_str(), waiting_pressures_.size(),
      waiting_pressures_dropped_);
    return;
  }
  {
    // Valid conversion: drop any previously held rejects.
    std::lock_guard<std::mutex> lock(mutex_pressure_wait_);
    waiting_pressures_.clear();
  }
  if (converted.latched_new_reference) {
    RCLCPP_INFO(
      this->get_logger(),
      "Pressure reference latched at P_ref=%.3f Pa (ISA h=%.3f m); "
      "relative altitude starts at 0 (EKF alt latch remains separate; "
      "first relative≈0 avoids a second offset). "
      "FluidPressure.variance ignored.",
      converted.pressure_pa, converted.h_isa_m);
  }

  DATA dat;
  dat.data_type = "alt";
  dat.alt.altitude = converted.alt.altitude;
  assign_acquisition_time(dat.alt.time, dat.alt.time_ns, converted.alt.time_ns);
  assign_acquisition_time(dat.time, dat.time_ns, converted.alt.time_ns);
  enqueue_observation(dat);
}

//--------------------------------------------------

void EKFslam::ManageBuffer(DATA &dat)
{
  string data_type = dat.data_type;

  bool overwritten = false;
  for (int i = 0; i < static_cast<int>(DataBuffer.size()); i++) {
    if (DataBuffer[i].data_type == data_type) {
      if (data_type == "frame") {
        ++diag_frames_overwritten_;
      }
      overwritten = true;
      DataBuffer.erase(DataBuffer.begin() + i);
      i--;
    }
  }
  if (time_diag::enabled()) {
    long int acqu_ms = dat.time;
    if (data_type == "frame") {
      acqu_ms = dat.frame.time != 0 ? dat.frame.time : dat.time;
    } else if (data_type == "attitude") {
      acqu_ms = dat.att.time != 0 ? dat.att.time : dat.time;
    } else if (data_type == "alt") {
      acqu_ms = dat.alt.time != 0 ? dat.alt.time : dat.time;
    }
    time_diag::record_measurement_buffered(data_type.c_str(), acqu_ms, overwritten);
  }
  DataBuffer.push_back(dat);
  if (data_type == "frame") {
    ++diag_frames_enqueued_;
  }
}

//----------------------------------------------------

DATA EKFslam::getData()
{
  return take_pending_measurement(/* for_init */ false, INT64_MAX);
}

DATA EKFslam::getDataForInit()
{
  bool logical_ok = false;
  const TimestampNs logical = read_logical_physical_time_ns(logical_ok);
  if (!logical_ok) {
    return DATA{};
  }
  const TimestampNs horizon = estimation_horizon(logical, PAR.Estimation_delay_s);
  const int64_t max_init_ns =
    horizon.valid ? horizon.ns : static_cast<int64_t>(INT64_MAX);
  return take_pending_measurement(/* for_init */ true, max_init_ns);
}

DATA EKFslam::take_pending_measurement(bool for_init, int64_t max_acq_ns)
{
  std::lock_guard<std::mutex> lock(mutex_dat);

  if (uses_timestamp_driven_ingress()) {
    PendingLatestSlots::PopResult popped;
    if (for_init && PAR.Attitude_update) {
      popped = pending_latest_slots_.take_earliest_attitude_not_after(max_acq_ns);
    } else {
      popped = pending_latest_slots_.select_and_take_oldest(
        range_assoc_state_, meas_selection_cfg_);
    }
    if (popped.available) {
      apply_range_frame_association_on_take(
        popped.dat, range_assoc_state_, meas_selection_cfg_);
      return popped.dat;
    }
    return DATA{};
  }

  // Legacy: association state is global to wall-clock getData path.
  static RangeFrameAssociationState assoc;

  DATA dat;

  for (int i = 0; i < static_cast<int>(DataBuffer.size()); i++) {
    if (DataBuffer[i].data_type == "speed") {
      dat = DataBuffer[i];
      DataBuffer.erase(DataBuffer.begin() + i);
      break;
    }
    if (DataBuffer[i].data_type == "odometry_diff") {
      dat = DataBuffer[i];
      DataBuffer.erase(DataBuffer.begin() + i);
      break;
    }
    if (DataBuffer[i].data_type == "odometry_vw") {
      dat = DataBuffer[i];
      DataBuffer.erase(DataBuffer.begin() + i);
      break;
    }
    if (DataBuffer[i].data_type == "attitude") {
      dat = DataBuffer[i];
      DataBuffer.erase(DataBuffer.begin() + i);
      break;
    }
    if (DataBuffer[i].data_type == "alt") {
      dat = DataBuffer[i];
      DataBuffer.erase(DataBuffer.begin() + i);
      note_altitude_for_fallback(assoc, dat.alt.altitude);
      break;
    }
    if (DataBuffer[i].data_type == "rangetobase") {
      dat = DataBuffer[i];
      DataBuffer.erase(DataBuffer.begin() + i);
      break;
    }
    if (DataBuffer[i].data_type == "range") {
      dat = DataBuffer[i];
      DataBuffer.erase(DataBuffer.begin() + i);

      if (note_downward_range(
          assoc, dat.range.range, dat.range.time,
          PAR.Range_assoc_min_m, PAR.Range_assoc_max_m))
      {
        break;
      } else {
        dat.data_type = "null";
        if (time_diag::enabled()) {
          time_diag::record_measurement_rejected("range", "assoc_gate");
        }
        break;
      }
    }
    if (DataBuffer[i].data_type == "frame") {
      dat = DataBuffer[i];
      DataBuffer.erase(DataBuffer.begin() + i);
      ++diag_frames_consumed_;

      dat.frame.range_type = associate_depth_to_frame(
        assoc, dat.frame.range, dat.frame.time,
        PAR.Range_allow_altitude_fallback);
      break;
    }
  }
  if (time_diag::enabled() && !dat.data_type.empty() && dat.data_type != "null") {
    long int acqu_ms = dat.time;
    if (dat.data_type == "frame") {
      acqu_ms = dat.frame.time != 0 ? dat.frame.time : dat.time;
    } else if (dat.data_type == "attitude") {
      acqu_ms = dat.att.time != 0 ? dat.att.time : dat.time;
    } else if (dat.data_type == "alt") {
      acqu_ms = dat.alt.time != 0 ? dat.alt.time : dat.time;
    } else if (dat.data_type == "speed") {
      acqu_ms = dat.spd.time != 0 ? dat.spd.time : dat.time;
    } else if (dat.data_type == "range") {
      acqu_ms = dat.range.time != 0 ? dat.range.time : dat.time;
    }
  time_diag::record_measurement_consumed(
      dat.data_type.c_str(), acqu_ms, 0, 0, false, 0);
  }

  return dat;
}

void EKFslam::apply_cycle_measurement_association(DATA & dat)
{
  apply_range_frame_association_on_take(dat, range_assoc_state_, meas_selection_cfg_);
  if (dat.data_type == "frame") {
    ++diag_frames_consumed_;
  }
}

bool EKFslam::uses_timestamp_driven_ingress() const
{
  return uses_timestamp_driven_estimator(PAR);
}

void EKFslam::configure_meas_selection_from_par()
{
  meas_selection_cfg_.attitude_min_interval_ms = PAR.Attitude_meas_min_interval_ms;
  meas_selection_cfg_.range_assoc_min_m = PAR.Range_assoc_min_m;
  meas_selection_cfg_.range_assoc_max_m = PAR.Range_assoc_max_m;
  meas_selection_cfg_.range_allow_altitude_fallback =
    PAR.Range_allow_altitude_fallback;
}

bool EKFslam::has_measurement_ingress_pending()
{
  std::lock_guard<std::mutex> lock(mutex_dat);
  if (uses_timestamp_driven_ingress()) {
    return pending_latest_slots_.occupied_slots() > 0;
  }
  return !DataBuffer.empty();
}

TimestampNs EKFslam::read_logical_physical_time_ns(bool & valid)
{
  valid = false;
  const auto clock = this->get_clock();
  if (!clock || clock->get_clock_type() != RCL_ROS_TIME) {
    return TimestampNs::Invalid();
  }
  // use_sim_time=true does not imply /clock has arrived. Wait until ROS
  // time is active so hardware (sim time off) and simulation share the
  // same source without treating an uninitialized sim clock as t=0.
  bool use_sim_time = false;
  (void)this->get_parameter("use_sim_time", use_sim_time);
  if (use_sim_time && !clock->ros_time_is_active()) {
    return TimestampNs::Invalid();
  }
  const TimestampNs t = TimestampNs::FromRos(clock->now());
  if (!t.valid) {
    return TimestampNs::Invalid();
  }
  valid = true;
  return t;
}

void EKFslam::clear_measurement_ingress_state()
{
  std::lock_guard<std::mutex> lock(mutex_dat);
  pending_latest_slots_.clear();
  range_assoc_state_ = RangeFrameAssociationState{};
  DataBuffer.clear();
  last_regular_output_state_ns_ = -1;
}

}  // namespace localslam
