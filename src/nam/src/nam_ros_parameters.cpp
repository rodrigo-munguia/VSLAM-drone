#include "nam_ros_parameters.hpp"

#include <algorithm>
#include <cstdint>
#include <limits>
#include <set>
#include <stdexcept>
#include <utility>

namespace nam
{

namespace
{

// Accumulates declare → get → assign with a single error string.
// Defaults are taken from the destination's current (ShippedDefaults) value.
class ParameterLoader
{
public:
  explicit ParameterLoader(rclcpp::Node & node)
  : node_(node) {}

  bool ok() const { return error_.empty(); }
  const std::string & error() const { return error_; }
  const std::vector<std::string> & names() const { return names_; }

  void f64(const std::string & name, double & dst)
  {
    if (!ok()) {
      return;
    }
    guarded(name, [&]() {
        declare_if_needed<double>(name, dst);
        dst = node_.get_parameter(name).as_double();
      });
  }

  void boolean(const std::string & name, bool & dst)
  {
    if (!ok()) {
      return;
    }
    guarded(name, [&]() {
        declare_if_needed<bool>(name, dst);
        dst = node_.get_parameter(name).as_bool();
      });
  }

  // Integer parameters are stored as int64 on the wire; range-checked to int.
  void i32(const std::string & name, int & dst)
  {
    if (!ok()) {
      return;
    }
    guarded(name, [&]() {
        declare_if_needed<int64_t>(name, static_cast<int64_t>(dst));
        const int64_t v = node_.get_parameter(name).as_int();
        if (v < std::numeric_limits<int>::min() ||
          v > std::numeric_limits<int>::max())
        {
          throw std::out_of_range("integer outside int range");
        }
        dst = static_cast<int>(v);
      });
  }

  void i64(const std::string & name, std::int64_t & dst)
  {
    if (!ok()) {
      return;
    }
    guarded(name, [&]() {
        declare_if_needed<int64_t>(name, dst);
        dst = node_.get_parameter(name).as_int();
      });
  }

  void str(const std::string & name, std::string & dst)
  {
    if (!ok()) {
      return;
    }
    guarded(name, [&]() {
        declare_if_needed<std::string>(name, dst);
        dst = node_.get_parameter(name).as_string();
      });
  }

  void fail(const std::string & message)
  {
    if (ok()) {
      error_ = message;
    }
  }

private:
  template<typename T>
  void declare_if_needed(const std::string & name, const T & default_value)
  {
    if (!node_.has_parameter(name)) {
      node_.declare_parameter<T>(name, default_value);
    }
  }

  template<typename Fn>
  void guarded(const std::string & name, Fn && fn)
  {
    names_.push_back(name);
    try {
      fn();
    } catch (const std::exception & e) {
      error_ = "parameter '" + name + "': " + e.what();
    }
  }

  rclcpp::Node & node_;
  std::string error_;
  std::vector<std::string> names_;
};

// Single table of operational keys so declaration, loading and the
// immutability list can never drift apart.
void bind_operational_parameters(ParameterLoader & L, NamConfig & c)
{
  // Motion model / process noise.
  L.f64("Lambda_omega", c.motion.lambda_omega);
  L.f64("Lambda_v", c.motion.lambda_v);
  L.f64("Sigma_alpha", c.process_noise.sigma_alpha);
  L.f64("Sigma_accel", c.process_noise.sigma_accel);

  // Measurement noise defaults.
  L.f64("Sigma_att_x", c.measurements.Sigma_att_x);
  L.f64("Sigma_att_y", c.measurements.Sigma_att_y);
  L.f64("Sigma_att_z", c.measurements.Sigma_att_z);
  L.f64("Sigma_pos_x", c.measurements.Sigma_pos_x);
  L.f64("Sigma_pos_y", c.measurements.Sigma_pos_y);
  L.f64("Sigma_pos_z", c.measurements.Sigma_pos_z);
  L.f64("Sigma_alt", c.measurements.Sigma_alt);
  L.f64("Sigma_vel_x", c.measurements.Sigma_vel_x);
  L.f64("Sigma_vel_y", c.measurements.Sigma_vel_y);
  L.f64("Sigma_vel_z", c.measurements.Sigma_vel_z);
  L.boolean("Velocity_aiding_enable", c.measurements.Velocity_aiding_enable);

  // Unobserved-rate initialization.
  L.f64("Sigma_init_omega", c.initialization.Sigma_init_omega);
  L.f64("Sigma_init_v_unobserved", c.initialization.Sigma_init_v_unobserved);

  // Innovation gating.
  L.boolean("Gate_att_enable", c.gating.attitude.enabled);
  L.f64("Gate_att_nis_threshold", c.gating.attitude.nis_threshold);
  L.boolean("Gate_pos_xy_enable", c.gating.position_xy.enabled);
  L.f64("Gate_pos_xy_nis_threshold", c.gating.position_xy.nis_threshold);
  L.boolean("Gate_pos_xyz_enable", c.gating.position_xyz.enabled);
  L.f64("Gate_pos_xyz_nis_threshold", c.gating.position_xyz.nis_threshold);
  L.boolean("Gate_alt_enable", c.gating.altitude.enabled);
  L.f64("Gate_alt_nis_threshold", c.gating.altitude.nis_threshold);
  L.boolean("Gate_vel_enable", c.gating.velocity_world.enabled);
  L.f64("Gate_vel_nis_threshold", c.gating.velocity_world.nis_threshold);

  // Per-modality update frequencies.
  L.f64("Attitude_update_frequency_Hz",
    c.attitude_scheduling.attitude_update_frequency_hz);
  L.f64("Position_xy_update_frequency_Hz",
    c.attitude_scheduling.position_xy_update_frequency_hz);
  L.f64("Position_xyz_update_frequency_Hz",
    c.attitude_scheduling.position_xyz_update_frequency_hz);
  L.f64("Altitude_update_frequency_Hz",
    c.attitude_scheduling.altitude_update_frequency_hz);
  L.f64("Velocity_update_frequency_Hz",
    c.attitude_scheduling.velocity_update_frequency_hz);

  // Regular estimator cycle (NAM-A3.6a.1).
  L.boolean("Estimator_cycle_enable", c.estimator_cycle.Estimator_cycle_enable);
  L.f64("Estimator_cycle_frequency_Hz",
    c.estimator_cycle.Estimator_cycle_frequency_Hz);
  L.i32("Estimator_cycle_max_catch_up",
    c.estimator_cycle.Estimator_cycle_max_catch_up);

  // Asynchronous buffer.
  L.f64("Measurement_reorder_window_ms",
    c.measurement_buffering.Measurement_reorder_window_ms);
  L.i32("Measurement_buffer_max_size",
    c.measurement_buffering.Measurement_buffer_max_size);

  // Historical attitude regression.
  auto & ha = c.historical_attitude;
  L.f64("Initialization_attitude_history_s", ha.Initialization_attitude_history_s);
  L.i32("Initialization_attitude_history_min_samples",
    ha.Initialization_attitude_history_min_samples);
  L.f64("Initialization_attitude_history_min_span_s",
    ha.Initialization_attitude_history_min_span_s);
  L.f64("Initialization_attitude_max_age_s", ha.Initialization_attitude_max_age_s);
  L.f64("Initialization_attitude_max_relative_rotation_rad",
    ha.Initialization_attitude_max_relative_rotation_rad);
  L.i32("Initialization_attitude_history_max_samples",
    ha.Initialization_attitude_history_max_samples);

  // Historical position regression.
  auto & hp = c.historical_position;
  L.f64("Initialization_position_history_s", hp.Initialization_position_history_s);
  L.i32("Initialization_position_history_min_samples",
    hp.Initialization_position_history_min_samples);
  L.f64("Initialization_position_history_min_span_s",
    hp.Initialization_position_history_min_span_s);
  L.f64("Initialization_position_max_age_s", hp.Initialization_position_max_age_s);
  L.i32("Initialization_position_history_max_samples",
    hp.Initialization_position_history_max_samples);

  // Historical initial uncertainty.
  auto & hu = c.historical_uncertainty;
  L.f64("Sigma_init_att_historical_x", hu.Sigma_init_att_historical_x);
  L.f64("Sigma_init_att_historical_y", hu.Sigma_init_att_historical_y);
  L.f64("Sigma_init_att_historical_z", hu.Sigma_init_att_historical_z);
  L.f64("Sigma_init_pos_historical_x", hu.Sigma_init_pos_historical_x);
  L.f64("Sigma_init_pos_historical_y", hu.Sigma_init_pos_historical_y);
  L.f64("Sigma_init_pos_historical_z", hu.Sigma_init_pos_historical_z);
  L.f64("Sigma_init_v_historical", hu.Sigma_init_v_historical);

  // Lifecycle.
  L.i32("Initialization_mode", c.lifecycle.Initialization_mode);
  L.i32("Position_initialization_mode", c.lifecycle.Position_initialization_mode);
  L.f64("Initialization_sync_tolerance_ms",
    c.lifecycle.Initialization_sync_tolerance_ms);

  L.i32("Max_landmarks", c.augmented_landmarks.Max_landmarks);

  // Autonomous landmark initialization (NAM-A4).
  auto & li = c.landmark_initialization;
  L.boolean("Landmark_init_enable", li.Landmark_init_enable);
  L.i32("Landmark_init_min_observations", li.Landmark_init_min_observations);
  L.f64("Landmark_init_min_baseline_m", li.Landmark_init_min_baseline_m);
  L.f64("Landmark_init_min_parallax_rad", li.Landmark_init_min_parallax_rad);
  L.f64("Landmark_init_max_reproj_px", li.Landmark_init_max_reproj_px);
  L.f64("Landmark_init_min_depth_m", li.Landmark_init_min_depth_m);
  L.f64("Landmark_init_max_depth_m", li.Landmark_init_max_depth_m);
  L.f64("Landmark_init_sigma_uv", li.Landmark_init_sigma_uv);
  L.f64("Landmark_init_sigma_depth", li.Landmark_init_sigma_depth);
  L.i32(
    "Landmark_init_max_attempts_per_frame",
    li.Landmark_init_max_attempts_per_frame);
  L.i32(
    "Landmark_init_max_births_per_frame", li.Landmark_init_max_births_per_frame);
  L.i32("Camera_pose_history_max", li.Camera_pose_history_max);

  // Progressive filtered initialization (NAM-QA-A1).
  L.boolean("Landmark_init_progressive_enable", li.Landmark_init_progressive_enable);
  L.i32("Landmark_init_min_valid_estimates", li.Landmark_init_min_valid_estimates);
  L.f64("Landmark_init_min_filter_span_s", li.Landmark_init_min_filter_span_s);
  L.f64("Landmark_init_parallax_tau_s", li.Landmark_init_parallax_tau_s);
  L.f64("Landmark_init_depth_tau_s", li.Landmark_init_depth_tau_s);
  L.f64(
    "Landmark_init_min_filtered_parallax_rad",
    li.Landmark_init_min_filtered_parallax_rad);
  L.f64(
    "Landmark_init_max_rel_depth_deviation",
    li.Landmark_init_max_rel_depth_deviation);
  L.f64("Landmark_init_min_new_baseline_m", li.Landmark_init_min_new_baseline_m);
  L.f64("Landmark_init_min_new_parallax_rad", li.Landmark_init_min_new_parallax_rad);
  L.f64(
    "Landmark_init_max_rel_depth_uncertainty",
    li.Landmark_init_max_rel_depth_uncertainty);
  L.f64("Landmark_init_min_velocity_mps", li.Landmark_init_min_velocity_mps);
  L.f64(
    "Landmark_init_max_tilt_rate_radps", li.Landmark_init_max_tilt_rate_radps);
  L.f64("Landmark_init_max_epipolar_sin", li.Landmark_init_max_epipolar_sin);
  L.f64(
    "Landmark_init_min_epipolar_baseline_m",
    li.Landmark_init_min_epipolar_baseline_m);
  L.f64(
    "Landmark_init_max_pair_depth_rel", li.Landmark_init_max_pair_depth_rel);

  // Bounded map management (NAM-A5).
  auto & mm = c.map_management;
  L.boolean("Map_management_enable", mm.Map_management_enable);
  L.boolean("Motion_priority_enable", mm.Motion_priority_enable);
  L.f64("Map_visibility_horizon_s", mm.Map_visibility_horizon_s);
  L.i32("Map_track_fail_tolerance", mm.Map_track_fail_tolerance);
  L.f64("Map_recent_observe_retain_s", mm.Map_recent_observe_retain_s);
  L.i32("Map_max_replacements_per_frame", mm.Map_max_replacements_per_frame);
  L.f64("Map_min_replacement_lifetime_s", mm.Map_min_replacement_lifetime_s);

  // Visual measurement correction (NAM-A2b.5).
  L.boolean(
    "Visual_correction_enable", c.visual_measurement.Visual_correction_enable);
  L.i32("Visual_update_mode", c.visual_measurement.Visual_update_mode);
  L.f64("Sigma_cam_uv", c.visual_measurement.Sigma_cam_uv);
  L.boolean("Gate_visual_enable", c.gating.visual.enabled);
  L.f64("Gate_visual_nis_threshold", c.gating.visual.nis_threshold);

  // Optical-flow tracking (NAM-A3.2). Provisional starting values.
  auto & of = c.optical_flow;
  L.i32("OF_window_size", of.OF_window_size);
  L.i32("OF_pyramid_max_level", of.OF_pyramid_max_level);
  L.i32("OF_max_iterations", of.OF_max_iterations);
  L.f64("OF_termination_epsilon", of.OF_termination_epsilon);
  L.boolean("OF_forward_backward_enable", of.OF_forward_backward_enable);
  L.f64("OF_forward_backward_max_error", of.OF_forward_backward_max_error);
  L.f64("OF_min_eigenvalue", of.OF_min_eigenvalue);
  L.f64("OF_min_corner_ratio", of.OF_min_corner_ratio);
  L.i32("OF_image_border_margin", of.OF_image_border_margin);
  L.i64("OF_max_tracking_interval_ns", of.OF_max_tracking_interval_ns);
  L.boolean("OF_navigation_assist_enable", of.OF_navigation_assist_enable);
  L.boolean(
    "OF_navigation_assist_fallback_enable", of.OF_navigation_assist_fallback_enable);
  L.boolean("OF_projection_gate_enable", of.OF_projection_gate_enable);
  L.f64("OF_projection_max_error_px", of.OF_projection_max_error_px);

  // Candidate feature management (NAM-A3.3 / A3.4b).
  auto & fm = c.feature_management;
  L.boolean("Feature_frontend_enable", fm.Feature_frontend_enable);
  L.i32("Feature_target_active_tracks", fm.Feature_target_active_tracks);
  L.i32("Feature_replenishment_threshold", fm.Feature_replenishment_threshold);
  L.i32("Feature_max_active_tracks", fm.Feature_max_active_tracks);
  L.i32("Feature_min_distance_px", fm.Feature_min_distance_px);
  L.i32("Feature_mapped_exclusion_radius_px", fm.Feature_mapped_exclusion_radius_px);
  L.f64("Feature_quality_level", fm.Feature_quality_level);
  L.i32("Feature_grid_columns", fm.Feature_grid_columns);
  L.i32("Feature_grid_rows", fm.Feature_grid_rows);
  L.i32("Feature_history_max_observations", fm.Feature_history_max_observations);
  L.i32("Feature_max_detector_candidates", fm.Feature_max_detector_candidates);
  L.i32("Feature_max_new_per_frame", fm.Feature_max_new_per_frame);
  L.i32("Feature_pending_frame_max", fm.Feature_pending_frame_max);
  L.boolean("Feature_map_aware_enable", fm.Feature_map_aware_enable);
  L.i32("Feature_max_mapped_tracks", fm.Feature_max_mapped_tracks);

  // Mapped descriptor recovery (NAM-A3.5).
  auto & rc = c.mapped_recovery;
  L.boolean("Recovery_enable", rc.Recovery_enable);
  L.i32("Recovery_max_landmarks_per_frame", rc.Recovery_max_landmarks_per_frame);
  L.f64("Recovery_retry_interval_s", rc.Recovery_retry_interval_s);
  L.f64("Recovery_max_search_radius_px", rc.Recovery_max_search_radius_px);
  L.f64("Recovery_min_search_radius_px", rc.Recovery_min_search_radius_px);
  L.f64("Recovery_nis_threshold", rc.Recovery_nis_threshold);
  L.i32("Recovery_max_candidates_per_region", rc.Recovery_max_candidates_per_region);
  L.i32("Recovery_descriptor_max_distance", rc.Recovery_descriptor_max_distance);
  L.f64("Recovery_descriptor_ratio", rc.Recovery_descriptor_ratio);
  L.f64("Recovery_max_uncertainty_radius_px", rc.Recovery_max_uncertainty_radius_px);
  L.i32("Recovery_descriptor_border_margin_px", rc.Recovery_descriptor_border_margin_px);
  L.i32("Recovery_target_support_margin_px", rc.Recovery_target_support_margin_px);

  // Camera-time prior (NAM-A3.4a).
  auto & cp = c.camera_time_prior;
  L.boolean("Camera_prior_enable", cp.Camera_prior_enable);
  L.i32("Camera_prior_mode", cp.Camera_prior_mode);
  L.i32("Camera_event_max_pending", cp.Camera_event_max_pending);
  L.i64("Camera_prior_max_gap_ns", cp.Camera_prior_max_gap_ns);
}

void bind_adapter_parameters(
  ParameterLoader & L, NamRosAdapterConfig & a,
  std::string & cov_policy, std::string & empty_policy, std::string & alt_source)
{
  L.str("World_frame_id", a.world_frame_id);
  L.str("Body_frame_id", a.body_frame_id);
  L.str("Attitude_topic", a.attitude_topic);
  L.str("Position_xy_topic", a.position_xy_topic);
  L.str("Position_xyz_topic", a.position_xyz_topic);
  L.str("Altitude_topic", a.altitude_topic);
  L.str("Altitude_point_topic", a.altitude_point_topic);
  L.str("Altitude_source", alt_source);
  L.str("Velocity_world_topic", a.velocity_world_topic);
  L.str("Odometry_topic", a.odometry_topic);
  L.str("Path_topic", a.path_topic);
  L.str("Landmarks_topic", a.landmarks_topic);
  L.i32("Path_max_poses", a.path_max_poses);
  L.str("Lifecycle_state_topic", a.lifecycle_state_topic);
  L.str("Enable_service", a.enable_service);
  L.str("Diagnostic_inject_service", a.diagnostic_inject_service);
  L.str("Covariance_policy", cov_policy);
  L.str("Empty_frame_policy", empty_policy);
  L.i32("Sensor_queue_depth", a.sensor_queue_depth);
  L.boolean("Visual_frontend_enable", a.visual_frontend_enable);
  L.str("Cam_image_topic", a.cam_image_topic);
  L.str("Cam_info_topic", a.cam_info_topic);
  L.str("Camera_image_domain", a.camera_image_domain);
  L.str("Expected_camera_frame", a.expected_camera_frame);
  L.boolean("Diagnostic_image_enable", a.diagnostic_image_enable);
  L.str("Diagnostic_image_topic", a.diagnostic_image_topic);
  L.boolean("Feature_diagnostic_masks_enable", a.feature_diagnostic_masks_enable);
  L.i32("Camera_info_queue_depth", a.camera_info_queue_depth);
  L.str("Landmark_init_birth_log", a.landmark_init_birth_log);
}

}  // namespace

const char * to_string(CovariancePolicy p)
{
  return p == CovariancePolicy::Configured ? "configured" : "message";
}

const char * to_string(EmptyFramePolicy p)
{
  return p == EmptyFramePolicy::AllowEmpty ? "allow" : "reject";
}

const char * to_string(AltitudeSource s)
{
  return s == AltitudeSource::MavrosRelative ? "mavros_relative" : "point_stamped";
}

NamRosAdapterConfig NamRosAdapterConfig::ShippedDefaults()
{
  NamRosAdapterConfig a;
#ifdef NAM_HAVE_MAVROS
  a.altitude_source = AltitudeSource::MavrosRelative;
#else
  a.altitude_source = AltitudeSource::PointStamped;
#endif
  return a;
}

bool NamRosAdapterConfig::is_valid(std::string * error) const
{
  auto fail = [&](const std::string & m) {
      if (error != nullptr) {
        *error = m;
      }
      return false;
    };
  if (world_frame_id != "map" && world_frame_id != "odom") {
    return fail("World_frame_id must be 'map' or 'odom', got '" + world_frame_id + "'");
  }
  if (body_frame_id.empty()) {
    return fail("Body_frame_id must not be empty");
  }
  const std::pair<const char *, const std::string *> topics[] = {
    {"Attitude_topic", &attitude_topic},
    {"Position_xy_topic", &position_xy_topic},
    {"Position_xyz_topic", &position_xyz_topic},
    {"Altitude_topic", &altitude_topic},
    {"Altitude_point_topic", &altitude_point_topic},
    {"Velocity_world_topic", &velocity_world_topic},
    {"Odometry_topic", &odometry_topic},
    {"Lifecycle_state_topic", &lifecycle_state_topic},
    {"Enable_service", &enable_service},
    {"Diagnostic_inject_service", &diagnostic_inject_service},
  };
  for (const auto & t : topics) {
    if (t.second->empty()) {
      return fail(std::string(t.first) + " must not be empty");
    }
  }
  // Path_topic / Landmarks_topic may be empty (viz disabled).
  if (path_max_poses < 1) {
    return fail("Path_max_poses must be >= 1");
  }
#ifndef NAM_HAVE_MAVROS
  if (altitude_source == AltitudeSource::MavrosRelative) {
    return fail(
      "Altitude_source 'mavros_relative' requires a build with mavros_msgs "
      "(NAM_HAVE_MAVROS); use 'point_stamped'");
  }
#endif
  if (sensor_queue_depth < 1 || sensor_queue_depth > 100000) {
    return fail("Sensor_queue_depth must be in [1, 100000]");
  }
  if (camera_image_domain != "raw" && camera_image_domain != "rectified") {
    return fail("Camera_image_domain must be 'raw' or 'rectified'");
  }
  if (cam_image_topic.empty() || cam_info_topic.empty()) {
    return fail("Cam_image_topic and Cam_info_topic must not be empty");
  }
  if (diagnostic_image_topic.empty()) {
    return fail("Diagnostic_image_topic must not be empty");
  }
  if (camera_info_queue_depth < 1 || camera_info_queue_depth > 1000) {
    return fail("Camera_info_queue_depth must be in [1, 1000]");
  }
  return true;
}

bool load_nam_ros_adapter_config_from_node(
  rclcpp::Node & node, NamRosAdapterConfig & out, std::string & error)
{
  NamRosAdapterConfig candidate = NamRosAdapterConfig::ShippedDefaults();
  std::string cov = to_string(candidate.covariance_policy);
  std::string empty = to_string(candidate.empty_frame_policy);
  std::string alt = "auto";  // resolves to the build default below

  ParameterLoader L(node);
  bind_adapter_parameters(L, candidate, cov, empty, alt);
  if (!L.ok()) {
    error = L.error();
    return false;
  }

  if (cov == "configured") {
    candidate.covariance_policy = CovariancePolicy::Configured;
  } else if (cov == "message") {
    candidate.covariance_policy = CovariancePolicy::Message;
  } else {
    error = "Covariance_policy must be 'configured' or 'message', got '" + cov + "'";
    return false;
  }
  if (empty == "allow") {
    candidate.empty_frame_policy = EmptyFramePolicy::AllowEmpty;
  } else if (empty == "reject") {
    candidate.empty_frame_policy = EmptyFramePolicy::RejectEmpty;
  } else {
    error = "Empty_frame_policy must be 'allow' or 'reject', got '" + empty + "'";
    return false;
  }
  if (alt == "auto") {
    // candidate.altitude_source already holds the build default.
  } else if (alt == "mavros_relative") {
    candidate.altitude_source = AltitudeSource::MavrosRelative;
  } else if (alt == "point_stamped") {
    candidate.altitude_source = AltitudeSource::PointStamped;
  } else {
    error = "Altitude_source must be 'auto', 'mavros_relative' or 'point_stamped', got '" +
      alt + "'";
    return false;
  }

  std::string why;
  if (!candidate.is_valid(&why)) {
    error = why;
    return false;
  }
  out = candidate;
  return true;
}

bool load_nam_config_from_node(
  rclcpp::Node & node, NamConfig & out, std::string & error)
{
  NamConfig candidate = NamConfig::ShippedDefaults();

  ParameterLoader L(node);
  bind_operational_parameters(L, candidate);
  if (!L.ok()) {
    error = L.error();
    return false;
  }

  // Declare + validate adapter keys too (visible to `ros2 param list`).
  NamRosAdapterConfig adapter_probe;
  if (!load_nam_ros_adapter_config_from_node(node, adapter_probe, error)) {
    return false;
  }

  if (validate_nam_config(candidate) != NamConfigStatus::Ok) {
    error = "NamConfig validation failed (invalid operational parameter value; "
      "values are rejected, never clamped)";
    return false;
  }
  out = candidate;
  return true;
}

std::vector<std::string> nam_immutable_parameter_names()
{
  // Explicit list; test_nam_ros_parameters verifies it equals the set of
  // parameters actually declared by load_nam_config_from_node() and covers
  // every key of config/nam_params.yaml, so it cannot silently drift.
  static const std::vector<std::string> kNames = []() {
      std::vector<std::string> n;
      // Operational keys (kept in sync with config/nam_params.yaml).
      const char * ops[] = {
        "Lambda_omega", "Lambda_v", "Sigma_alpha", "Sigma_accel",
        "Sigma_att_x", "Sigma_att_y", "Sigma_att_z",
        "Sigma_pos_x", "Sigma_pos_y", "Sigma_pos_z", "Sigma_alt",
        "Sigma_vel_x", "Sigma_vel_y", "Sigma_vel_z", "Velocity_aiding_enable",
        "Sigma_init_omega", "Sigma_init_v_unobserved",
        "Gate_att_enable", "Gate_att_nis_threshold",
        "Gate_pos_xy_enable", "Gate_pos_xy_nis_threshold",
        "Gate_pos_xyz_enable", "Gate_pos_xyz_nis_threshold",
        "Gate_alt_enable", "Gate_alt_nis_threshold",
        "Gate_vel_enable", "Gate_vel_nis_threshold",
        "Attitude_update_frequency_Hz", "Position_xy_update_frequency_Hz",
        "Position_xyz_update_frequency_Hz", "Altitude_update_frequency_Hz",
        "Velocity_update_frequency_Hz",
        "Estimator_cycle_enable", "Estimator_cycle_frequency_Hz",
        "Estimator_cycle_max_catch_up",
        "Measurement_reorder_window_ms", "Measurement_buffer_max_size",
        "Initialization_attitude_history_s",
        "Initialization_attitude_history_min_samples",
        "Initialization_attitude_history_min_span_s",
        "Initialization_attitude_max_age_s",
        "Initialization_attitude_max_relative_rotation_rad",
        "Initialization_attitude_history_max_samples",
        "Initialization_position_history_s",
        "Initialization_position_history_min_samples",
        "Initialization_position_history_min_span_s",
        "Initialization_position_max_age_s",
        "Initialization_position_history_max_samples",
        "Sigma_init_att_historical_x", "Sigma_init_att_historical_y",
        "Sigma_init_att_historical_z",
        "Sigma_init_pos_historical_x", "Sigma_init_pos_historical_y",
        "Sigma_init_pos_historical_z", "Sigma_init_v_historical",
        "Initialization_mode", "Position_initialization_mode",
        "Initialization_sync_tolerance_ms", "Max_landmarks",
        "Landmark_init_enable", "Landmark_init_min_observations",
        "Landmark_init_min_baseline_m", "Landmark_init_min_parallax_rad",
        "Landmark_init_max_reproj_px", "Landmark_init_min_depth_m",
        "Landmark_init_max_depth_m", "Landmark_init_sigma_uv",
        "Landmark_init_sigma_depth", "Landmark_init_max_attempts_per_frame",
        "Landmark_init_max_births_per_frame", "Camera_pose_history_max",
        "Landmark_init_progressive_enable",
        "Landmark_init_min_valid_estimates",
        "Landmark_init_min_filter_span_s",
        "Landmark_init_parallax_tau_s",
        "Landmark_init_depth_tau_s",
        "Landmark_init_min_filtered_parallax_rad",
        "Landmark_init_max_rel_depth_deviation",
        "Landmark_init_min_new_baseline_m",
        "Landmark_init_min_new_parallax_rad",
        "Landmark_init_max_rel_depth_uncertainty",
        "Landmark_init_min_velocity_mps",
        "Landmark_init_max_tilt_rate_radps",
        "Landmark_init_max_epipolar_sin",
        "Landmark_init_min_epipolar_baseline_m",
        "Landmark_init_max_pair_depth_rel",
        "Map_management_enable", "Motion_priority_enable",
        "Map_visibility_horizon_s", "Map_track_fail_tolerance",
        "Map_recent_observe_retain_s", "Map_max_replacements_per_frame",
        "Map_min_replacement_lifetime_s",
        "Visual_correction_enable", "Visual_update_mode", "Sigma_cam_uv",
        "Gate_visual_enable", "Gate_visual_nis_threshold",
        "OF_window_size", "OF_pyramid_max_level", "OF_max_iterations",
        "OF_termination_epsilon", "OF_forward_backward_enable",
        "OF_forward_backward_max_error", "OF_min_eigenvalue",
        "OF_min_corner_ratio",
        "OF_image_border_margin", "OF_max_tracking_interval_ns",
        "OF_navigation_assist_enable", "OF_navigation_assist_fallback_enable",
        "OF_projection_gate_enable", "OF_projection_max_error_px",
        "Feature_frontend_enable", "Feature_target_active_tracks",
        "Feature_replenishment_threshold", "Feature_max_active_tracks",
        "Feature_min_distance_px", "Feature_mapped_exclusion_radius_px",
        "Feature_quality_level", "Feature_grid_columns", "Feature_grid_rows",
        "Feature_history_max_observations", "Feature_max_detector_candidates",
        "Feature_max_new_per_frame", "Feature_max_mapped_tracks",
        "Feature_pending_frame_max", "Feature_map_aware_enable",
        "Recovery_enable", "Recovery_max_landmarks_per_frame",
        "Recovery_retry_interval_s", "Recovery_max_search_radius_px",
        "Recovery_min_search_radius_px", "Recovery_nis_threshold",
        "Recovery_max_candidates_per_region", "Recovery_descriptor_max_distance",
        "Recovery_descriptor_ratio", "Recovery_max_uncertainty_radius_px",
        "Recovery_descriptor_border_margin_px", "Recovery_target_support_margin_px",
        "Camera_prior_enable", "Camera_prior_mode",
        "Camera_event_max_pending", "Camera_prior_max_gap_ns",
        // Adapter keys.
        "World_frame_id", "Body_frame_id", "Attitude_topic",
        "Position_xy_topic", "Position_xyz_topic", "Altitude_topic",
        "Altitude_point_topic", "Altitude_source", "Velocity_world_topic",
        "Odometry_topic", "Path_topic", "Landmarks_topic", "Path_max_poses",
        "Lifecycle_state_topic", "Enable_service",
        "Diagnostic_inject_service",
        "Covariance_policy", "Empty_frame_policy", "Sensor_queue_depth",
        "Visual_frontend_enable", "Cam_image_topic", "Cam_info_topic",
        "Camera_image_domain", "Expected_camera_frame",
        "Diagnostic_image_enable", "Diagnostic_image_topic",
        "Feature_diagnostic_masks_enable",
        "Camera_info_queue_depth", "Landmark_init_birth_log"};
      for (const char * k : ops) {
        n.emplace_back(k);
      }
      return n;
    }();
  return kNames;
}

rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
install_nam_parameter_immutability_guard(rclcpp::Node & node)
{
  const auto names = nam_immutable_parameter_names();
  const std::set<std::string> frozen(names.begin(), names.end());
  rclcpp::Logger logger = node.get_logger();
  return node.add_on_set_parameters_callback(
    [frozen, logger](const std::vector<rclcpp::Parameter> & params) {
      rcl_interfaces::msg::SetParametersResult result;
      result.successful = true;
      for (const auto & p : params) {
        if (frozen.count(p.get_name()) != 0) {
          result.successful = false;
          result.reason = "NAM parameter '" + p.get_name() +
            "' is immutable at runtime (restart the node to change it)";
          RCLCPP_WARN(logger, "%s", result.reason.c_str());
          break;
        }
      }
      return result;
    });
}

}  // namespace nam
