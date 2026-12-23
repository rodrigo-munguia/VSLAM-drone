#include "nam_config.hpp"

#include "landmark_index.hpp"
#include "timestamp.hpp"

#include <algorithm>
#include <cmath>
#include <optional>

namespace nam
{
namespace
{

bool positive_finite(double x)
{
  return std::isfinite(x) && x > 0.0;
}

bool nonnegative_finite(double x)
{
  return std::isfinite(x) && x >= 0.0;
}

arma::mat::fixed<3, 3> diag3(double a, double b, double c)
{
  arma::mat::fixed<3, 3> M;
  M.zeros();
  M(0, 0) = a;
  M(1, 1) = b;
  M(2, 2) = c;
  return M;
}

arma::mat::fixed<2, 2> diag2(double a, double b)
{
  arma::mat::fixed<2, 2> M;
  M.zeros();
  M(0, 0) = a;
  M(1, 1) = b;
  return M;
}

}  // namespace

bool MeasurementNoiseStddevs::is_valid() const
{
  return positive_finite(Sigma_att_x) && positive_finite(Sigma_att_y) &&
         positive_finite(Sigma_att_z) && positive_finite(Sigma_pos_x) &&
         positive_finite(Sigma_pos_y) && positive_finite(Sigma_pos_z) &&
         positive_finite(Sigma_alt) && positive_finite(Sigma_vel_x) &&
         positive_finite(Sigma_vel_y) && positive_finite(Sigma_vel_z);
}

bool HistoricalAttitudeInitializationConfig::is_valid() const
{
  return to_historical_attitude_config().has_value();
}

std::optional<HistoricalAttitudeConfig>
HistoricalAttitudeInitializationConfig::to_historical_attitude_config() const
{
  if (!std::isfinite(Initialization_attitude_history_s) ||
      !(Initialization_attitude_history_s > 0.0))
  {
    return std::nullopt;
  }
  if (Initialization_attitude_history_min_samples < 2) {
    return std::nullopt;
  }
  if (!std::isfinite(Initialization_attitude_history_min_span_s) ||
      !(Initialization_attitude_history_min_span_s > 0.0) ||
      Initialization_attitude_history_min_span_s >
        Initialization_attitude_history_s)
  {
    return std::nullopt;
  }
  if (!std::isfinite(Initialization_attitude_max_age_s) ||
      Initialization_attitude_max_age_s < 0.0 ||
      Initialization_attitude_max_age_s > Initialization_attitude_history_s)
  {
    return std::nullopt;
  }
  if (!std::isfinite(Initialization_attitude_max_relative_rotation_rad) ||
      !(Initialization_attitude_max_relative_rotation_rad > 0.0) ||
      !(Initialization_attitude_max_relative_rotation_rad <
         3.14159265358979323846))
  {
    return std::nullopt;
  }
  HistoricalAttitudeConfig c;
  c.window_s = Initialization_attitude_history_s;
  c.min_samples =
    static_cast<std::size_t>(Initialization_attitude_history_min_samples);
  c.min_span_s = Initialization_attitude_history_min_span_s;
  c.max_age_s = Initialization_attitude_max_age_s;
  c.max_relative_rotation_rad =
    Initialization_attitude_max_relative_rotation_rad;
  if (!c.is_valid()) {
    return std::nullopt;
  }
  if (Initialization_attitude_history_max_samples <= 0 ||
      Initialization_attitude_history_max_samples <
        Initialization_attitude_history_min_samples)
  {
    return std::nullopt;
  }
  return c;
}

bool HistoricalPositionInitializationConfig::is_valid() const
{
  return to_historical_position_config().has_value();
}

std::optional<HistoricalPositionConfig>
HistoricalPositionInitializationConfig::to_historical_position_config() const
{
  HistoricalPositionConfig c;
  c.window_s = Initialization_position_history_s;
  c.min_samples =
    static_cast<std::size_t>(Initialization_position_history_min_samples);
  c.min_span_s = Initialization_position_history_min_span_s;
  c.max_age_s = Initialization_position_max_age_s;
  if (Initialization_position_history_min_samples < 2) {
    return std::nullopt;
  }
  if (Initialization_position_history_max_samples <= 0 ||
      Initialization_position_history_max_samples <
        Initialization_position_history_min_samples)
  {
    return std::nullopt;
  }
  if (!c.is_valid()) {
    return std::nullopt;
  }
  return c;
}

bool MeasurementBufferingConfig::is_valid() const
{
  if (!std::isfinite(Measurement_reorder_window_ms) ||
      Measurement_reorder_window_ms < 0.0)
  {
    return false;
  }
  // Must convert to representable nonnegative ns within timestamp domain.
  const double ns = Measurement_reorder_window_ms * 1.0e6;
  if (!(ns <= static_cast<double>(kTimestampMax))) {
    return false;
  }
  if (Measurement_buffer_max_size <= 0) {
    return false;
  }
  return true;
}

std::optional<MeasurementBufferConfig> MeasurementBufferingConfig::to_buffer_config()
  const
{
  if (!is_valid()) {
    return std::nullopt;
  }
  MeasurementBufferConfig out;
  out.reorder_window_ns =
    static_cast<Timestamp>(std::llround(Measurement_reorder_window_ms * 1.0e6));
  if (out.reorder_window_ns < 0 || !timestamp_in_domain(out.reorder_window_ns)) {
    return std::nullopt;
  }
  out.max_pending = static_cast<std::size_t>(Measurement_buffer_max_size);
  if (!out.is_valid()) {
    return std::nullopt;
  }
  return out;
}

NamConfig NamConfig::ShippedDefaults()
{
  NamConfig c;
  c.motion.lambda_omega = 0.0;
  c.motion.lambda_v = 0.0;
  // Provisional operational defaults (NAM-A2b.6b); not real-flight calibrated.
  c.process_noise.sigma_alpha = 0.25;
  c.process_noise.sigma_accel = 4.0;

  c.measurements = MeasurementNoiseStddevs{};
  c.initialization = InitializationStddevs{};
  c.gating = MeasurementGatingConfig{};
  c.attitude_scheduling = MeasurementSchedulingConfig{};
  c.attitude_scheduling.attitude_update_frequency_hz =
    kDefaultAttitudeUpdateFrequencyHz;
  c.attitude_scheduling.position_xy_update_frequency_hz = 0.0;
  c.attitude_scheduling.position_xyz_update_frequency_hz = 0.0;
  c.attitude_scheduling.altitude_update_frequency_hz = 0.0;
  c.attitude_scheduling.velocity_update_frequency_hz = 0.0;
  c.measurement_buffering = MeasurementBufferingConfig{};
  c.historical_attitude = HistoricalAttitudeInitializationConfig{};
  c.historical_position = HistoricalPositionInitializationConfig{};
  c.historical_uncertainty = HistoricalInitializationUncertaintyFileConfig{};
  c.lifecycle = NavigationLifecycleConfig{};
  c.estimator_cycle = EstimatorCycleConfig{};
  c.augmented_landmarks = AugmentedLandmarkConfig{};
  c.visual_measurement = VisualMeasurementFileConfig{};
  c.optical_flow = OpticalFlowConfig{};
  c.feature_management = FeatureManagementConfig{};
  c.camera_time_prior = CameraPriorConfig{};
  return c;
}

bool EstimatorCycleConfig::is_valid() const
{
  if (Estimator_cycle_max_catch_up <= 0) {
    return false;
  }
  if (!Estimator_cycle_enable) {
    return true;
  }
  return measurement_frequency_hz_is_valid(Estimator_cycle_frequency_Hz) &&
         Estimator_cycle_frequency_Hz > 0.0;
}

bool FeatureManagementConfig::is_valid() const
{
  if (Feature_target_active_tracks <= 0 ||
      Feature_replenishment_threshold < 0 ||
      Feature_max_active_tracks <= 0)
  {
    return false;
  }
  if (Feature_replenishment_threshold > Feature_max_active_tracks) {
    return false;
  }
  if (Feature_target_active_tracks > Feature_max_active_tracks) {
    return false;
  }
  if (Feature_min_distance_px <= 0 || Feature_mapped_exclusion_radius_px < 0) {
    return false;
  }
  if (!std::isfinite(Feature_quality_level) || Feature_quality_level <= 0.0 ||
      Feature_quality_level >= 1.0)
  {
    return false;
  }
  if (Feature_grid_columns <= 0 || Feature_grid_rows <= 0) {
    return false;
  }
  if (Feature_history_max_observations <= 0) {
    return false;
  }
  if (Feature_max_detector_candidates <= 0 || Feature_max_new_per_frame <= 0) {
    return false;
  }
  if (Feature_max_mapped_tracks <= 0) {
    return false;
  }
  if (Feature_pending_frame_max <= 0) {
    return false;
  }
  return true;
}

bool MappedRecoveryConfig::is_valid() const
{
  if (Recovery_max_landmarks_per_frame <= 0) {
    return false;
  }
  if (!std::isfinite(Recovery_retry_interval_s) || Recovery_retry_interval_s < 0.0) {
    return false;
  }
  if (!std::isfinite(Recovery_max_search_radius_px) ||
      Recovery_max_search_radius_px <= 0.0 ||
      !std::isfinite(Recovery_min_search_radius_px) ||
      Recovery_min_search_radius_px <= 0.0 ||
      Recovery_min_search_radius_px > Recovery_max_search_radius_px)
  {
    return false;
  }
  if (!std::isfinite(Recovery_nis_threshold) || Recovery_nis_threshold <= 0.0) {
    return false;
  }
  if (Recovery_max_candidates_per_region <= 0) {
    return false;
  }
  if (Recovery_descriptor_max_distance < 0) {
    return false;
  }
  if (!std::isfinite(Recovery_descriptor_ratio) ||
      Recovery_descriptor_ratio <= 0.0 || Recovery_descriptor_ratio > 1.0)
  {
    return false;
  }
  if (!std::isfinite(Recovery_max_uncertainty_radius_px) ||
      Recovery_max_uncertainty_radius_px < Recovery_max_search_radius_px)
  {
    return false;
  }
  if (Recovery_descriptor_border_margin_px < 0 ||
      Recovery_target_support_margin_px < 0)
  {
    return false;
  }
  return true;
}

bool OpticalFlowConfig::is_valid() const
{
  if (OF_window_size < 3 || (OF_window_size % 2) == 0) {
    return false;
  }
  if (OF_pyramid_max_level < 0) {
    return false;
  }
  if (OF_max_iterations <= 0) {
    return false;
  }
  if (!std::isfinite(OF_termination_epsilon) || OF_termination_epsilon <= 0.0) {
    return false;
  }
  if (!std::isfinite(OF_min_eigenvalue) || OF_min_eigenvalue < 0.0) {
    return false;
  }
  if (!std::isfinite(OF_min_corner_ratio) || OF_min_corner_ratio < 0.0 ||
      OF_min_corner_ratio > 1.0)
  {
    return false;
  }
  if (OF_image_border_margin < 0) {
    return false;
  }
  if (OF_max_tracking_interval_ns < 0) {
    return false;
  }
  if (OF_forward_backward_enable) {
    if (!std::isfinite(OF_forward_backward_max_error) ||
        OF_forward_backward_max_error <= 0.0) {
      return false;
    }
  }
  if (OF_projection_max_error_px <= 0.0 ||
      !std::isfinite(OF_projection_max_error_px))
  {
    return false;
  }
  return true;
}

bool OpticalFlowConfig::is_compatible_with_image(int width, int height) const
{
  if (!is_valid() || width <= 0 || height <= 0) {
    return false;
  }
  const int usable_w = width - 2 * OF_image_border_margin;
  const int usable_h = height - 2 * OF_image_border_margin;
  return usable_w > 0 && usable_h > 0;
}

bool HistoricalInitializationUncertaintyFileConfig::is_valid() const
{
  return to_uncertainty_config(0.5).is_valid() &&
         std::isfinite(Sigma_init_att_historical_x) &&
         Sigma_init_att_historical_x > 0.0 &&
         std::isfinite(Sigma_init_att_historical_y) &&
         Sigma_init_att_historical_y > 0.0 &&
         std::isfinite(Sigma_init_att_historical_z) &&
         Sigma_init_att_historical_z > 0.0 &&
         std::isfinite(Sigma_init_pos_historical_x) &&
         Sigma_init_pos_historical_x > 0.0 &&
         std::isfinite(Sigma_init_pos_historical_y) &&
         Sigma_init_pos_historical_y > 0.0 &&
         std::isfinite(Sigma_init_pos_historical_z) &&
         Sigma_init_pos_historical_z > 0.0 &&
         std::isfinite(Sigma_init_v_historical) &&
         Sigma_init_v_historical > 0.0;
}

HistoricalInitializationUncertaintyConfig
HistoricalInitializationUncertaintyFileConfig::to_uncertainty_config(
  double sigma_init_omega) const
{
  HistoricalInitializationUncertaintyConfig c;
  c.sigma_att_x = Sigma_init_att_historical_x;
  c.sigma_att_y = Sigma_init_att_historical_y;
  c.sigma_att_z = Sigma_init_att_historical_z;
  c.sigma_pos_x = Sigma_init_pos_historical_x;
  c.sigma_pos_y = Sigma_init_pos_historical_y;
  c.sigma_pos_z = Sigma_init_pos_historical_z;
  c.sigma_v = Sigma_init_v_historical;
  c.sigma_omega = sigma_init_omega;
  return c;
}

bool AugmentedLandmarkConfig::is_valid() const
{
  if (Max_landmarks < 0) {
    return false;
  }
  const std::size_t n = static_cast<std::size_t>(Max_landmarks);
  const std::size_t nav = static_cast<std::size_t>(kNavStateDim);
  const std::size_t tail = n * static_cast<std::size_t>(kLandmarkDim);
  return nav + tail >= nav;
}

std::size_t NamConfig::max_landmarks() const
{
  return static_cast<std::size_t>(augmented_landmarks.Max_landmarks);
}

bool NavigationLifecycleConfig::is_valid() const
{
  if (Initialization_mode != 0 && Initialization_mode != 1) {
    return false;
  }
  if (Position_initialization_mode != 0 && Position_initialization_mode != 1) {
    return false;
  }
  if (!std::isfinite(Initialization_sync_tolerance_ms) ||
      Initialization_sync_tolerance_ms < 0.0)
  {
    return false;
  }
  const double ns = Initialization_sync_tolerance_ms * 1.0e6;
  if (!(ns <= static_cast<double>(kTimestampMax))) {
    return false;
  }
  return true;
}

PositionInitializationPath NavigationLifecycleConfig::position_path() const
{
  if (Position_initialization_mode == 0) {
    return PositionInitializationPath::Xyz;
  }
  if (Position_initialization_mode == 1) {
    return PositionInitializationPath::XyAltitude;
  }
  return PositionInitializationPath::None;
}

bool NamConfig::is_valid() const
{
  if (!(motion.is_valid() && process_noise.is_valid() &&
        measurements.is_valid() && initialization.is_valid() &&
        historical_attitude.is_valid() && historical_position.is_valid() &&
        historical_uncertainty.is_valid() && lifecycle.is_valid() &&
        estimator_cycle.is_valid() && gating.is_valid() &&
        attitude_scheduling.is_valid() && measurement_buffering.is_valid() &&
        augmented_landmarks.is_valid() && landmark_initialization.is_valid() &&
        map_management.is_valid() &&
        visual_measurement.is_valid() &&
        optical_flow.is_valid() && feature_management.is_valid() &&
        camera_time_prior.is_valid() && mapped_recovery.is_valid()))
  {
    return false;
  }
  // Cycle frequency must not be slower than any finite active correction rate.
  if (estimator_cycle.Estimator_cycle_enable) {
    const double f_cycle = estimator_cycle.Estimator_cycle_frequency_Hz;
    const double freqs[] = {
      attitude_scheduling.attitude_update_frequency_hz,
      attitude_scheduling.position_xy_update_frequency_hz,
      attitude_scheduling.position_xyz_update_frequency_hz,
      attitude_scheduling.altitude_update_frequency_hz,
      attitude_scheduling.velocity_update_frequency_hz};
    double f_max = 0.0;
    for (double f : freqs) {
      if (f > f_max) {
        f_max = f;
      }
    }
    if (f_max > 0.0 && !(f_cycle + 1.0e-12 >= f_max)) {
      return false;
    }
  }
  return true;
}

VisualCorrectionConfig NamConfig::visual_correction_config() const
{
  return visual_measurement.to_visual_correction_config(gating.visual);
}

MeasurementBufferConfig NamConfig::buffer_config() const
{
  const auto opt = measurement_buffering.to_buffer_config();
  if (opt.has_value()) {
    return *opt;
  }
  return MeasurementBufferConfig{};
}

HistoricalAttitudeConfig NamConfig::historical_attitude_config() const
{
  const auto opt = historical_attitude.to_historical_attitude_config();
  if (opt.has_value()) {
    return *opt;
  }
  return HistoricalAttitudeConfig{};
}

HistoricalPositionConfig NamConfig::historical_position_config() const
{
  const auto opt = historical_position.to_historical_position_config();
  if (opt.has_value()) {
    return *opt;
  }
  return HistoricalPositionConfig{};
}

HistoricalNavigationCollectorConfig NamConfig::historical_collector_config() const
{
  HistoricalNavigationCollectorConfig c;
  c.attitude = historical_attitude_config();
  c.position = historical_position_config();
  c.attitude_max_samples = static_cast<std::size_t>(std::max(
    0, historical_attitude.Initialization_attitude_history_max_samples));
  c.position_max_samples = static_cast<std::size_t>(std::max(
    0, historical_position.Initialization_position_history_max_samples));
  c.velocity_aiding_enable = measurements.Velocity_aiding_enable;
  return c;
}

HistoricalInitializationUncertaintyConfig
NamConfig::historical_initialization_uncertainty_config() const
{
  return historical_uncertainty.to_uncertainty_config(
    initialization.Sigma_init_omega);
}

NavigationInitializationConfig NamConfig::initialization_config() const
{
  return NavigationInitializationConfig::FromIsotropicStddevs(
    initialization.Sigma_init_omega,
    initialization.Sigma_init_v_unobserved);
}

arma::mat::fixed<3, 3> NamConfig::default_attitude_R_theta() const
{
  return diag3(
    measurements.Sigma_att_x * measurements.Sigma_att_x,
    measurements.Sigma_att_y * measurements.Sigma_att_y,
    measurements.Sigma_att_z * measurements.Sigma_att_z);
}

arma::mat::fixed<2, 2> NamConfig::default_position_R_xy() const
{
  return diag2(
    measurements.Sigma_pos_x * measurements.Sigma_pos_x,
    measurements.Sigma_pos_y * measurements.Sigma_pos_y);
}

arma::mat::fixed<3, 3> NamConfig::default_position_R_xyz() const
{
  return diag3(
    measurements.Sigma_pos_x * measurements.Sigma_pos_x,
    measurements.Sigma_pos_y * measurements.Sigma_pos_y,
    measurements.Sigma_pos_z * measurements.Sigma_pos_z);
}

double NamConfig::default_altitude_variance() const
{
  return measurements.Sigma_alt * measurements.Sigma_alt;
}

arma::mat::fixed<3, 3> NamConfig::default_velocity_R_v() const
{
  return diag3(
    measurements.Sigma_vel_x * measurements.Sigma_vel_x,
    measurements.Sigma_vel_y * measurements.Sigma_vel_y,
    measurements.Sigma_vel_z * measurements.Sigma_vel_z);
}

NamConfigStatus validate_nam_config(const NamConfig & config)
{
  if (!config.is_valid()) {
    return NamConfigStatus::Invalid;
  }
  if (!nonnegative_finite(config.motion.lambda_omega) ||
      !nonnegative_finite(config.motion.lambda_v)) {
    return NamConfigStatus::Invalid;
  }
  if (!nonnegative_finite(config.process_noise.sigma_alpha) ||
      !nonnegative_finite(config.process_noise.sigma_accel)) {
    return NamConfigStatus::Invalid;
  }
  if (config.gating.attitude.enabled &&
      !(config.gating.attitude.nis_threshold > 0.0)) {
    return NamConfigStatus::Invalid;
  }
  return NamConfigStatus::Ok;
}

bool assign_nam_config(NamConfig & destination, const NamConfig & candidate)
{
  if (validate_nam_config(candidate) != NamConfigStatus::Ok) {
    return false;
  }
  destination = candidate;
  return true;
}

std::string nam_params_yaml_filename()
{
  return "nam_params.yaml";
}

bool nam_params_yaml_contains_required_keys(const std::string & yaml_text)
{
  const char * keys[] = {
    "Lambda_omega:",
    "Lambda_v:",
    "Sigma_alpha:",
    "Sigma_accel:",
    "Sigma_att_x:",
    "Sigma_att_y:",
    "Sigma_att_z:",
    "Sigma_pos_x:",
    "Sigma_pos_y:",
    "Sigma_pos_z:",
    "Sigma_alt:",
    "Sigma_vel_x:",
    "Sigma_vel_y:",
    "Sigma_vel_z:",
    "Velocity_aiding_enable:",
    "Sigma_init_omega:",
    "Sigma_init_v_unobserved:",
    "Gate_att_enable:",
    "Gate_att_nis_threshold:",
    "Gate_pos_xy_enable:",
    "Gate_pos_xy_nis_threshold:",
    "Gate_pos_xyz_enable:",
    "Gate_pos_xyz_nis_threshold:",
    "Gate_alt_enable:",
    "Gate_alt_nis_threshold:",
    "Gate_vel_enable:",
    "Gate_vel_nis_threshold:",
    "Attitude_update_frequency_Hz:",
    "Position_xy_update_frequency_Hz:",
    "Position_xyz_update_frequency_Hz:",
    "Altitude_update_frequency_Hz:",
    "Velocity_update_frequency_Hz:",
    "Estimator_cycle_enable:",
    "Estimator_cycle_frequency_Hz:",
    "Estimator_cycle_max_catch_up:",
    "Measurement_reorder_window_ms:",
    "Measurement_buffer_max_size:",
    "Initialization_attitude_history_s:",
    "Initialization_attitude_history_min_samples:",
    "Initialization_attitude_history_min_span_s:",
    "Initialization_attitude_max_age_s:",
    "Initialization_attitude_max_relative_rotation_rad:",
    "Initialization_attitude_history_max_samples:",
    "Initialization_position_history_s:",
    "Initialization_position_history_min_samples:",
    "Initialization_position_history_min_span_s:",
    "Initialization_position_max_age_s:",
    "Initialization_position_history_max_samples:",
    "Sigma_init_att_historical_x:",
    "Sigma_init_att_historical_y:",
    "Sigma_init_att_historical_z:",
    "Sigma_init_pos_historical_x:",
    "Sigma_init_pos_historical_y:",
    "Sigma_init_pos_historical_z:",
    "Sigma_init_v_historical:",
    "Initialization_mode:",
    "Position_initialization_mode:",
    "Initialization_sync_tolerance_ms:",
    "Max_landmarks:",
    "Landmark_init_enable:",
    "Landmark_init_min_observations:",
    "Landmark_init_min_baseline_m:",
    "Landmark_init_min_parallax_rad:",
    "Landmark_init_max_reproj_px:",
    "Landmark_init_min_depth_m:",
    "Landmark_init_max_depth_m:",
    "Landmark_init_sigma_uv:",
    "Landmark_init_sigma_depth:",
    "Landmark_init_max_attempts_per_frame:",
    "Landmark_init_max_births_per_frame:",
    "Camera_pose_history_max:",
    "Landmark_init_progressive_enable:",
    "Landmark_init_min_valid_estimates:",
    "Landmark_init_min_filter_span_s:",
    "Landmark_init_parallax_tau_s:",
    "Landmark_init_depth_tau_s:",
    "Landmark_init_min_filtered_parallax_rad:",
    "Landmark_init_max_rel_depth_deviation:",
    "Landmark_init_min_new_baseline_m:",
    "Landmark_init_min_new_parallax_rad:",
    "Landmark_init_max_rel_depth_uncertainty:",
    "Landmark_init_min_velocity_mps:",
    "Landmark_init_max_tilt_rate_radps:",
    "Landmark_init_max_epipolar_sin:",
    "Landmark_init_min_epipolar_baseline_m:",
    "Landmark_init_max_pair_depth_rel:",
    "Map_management_enable:",
    "Motion_priority_enable:",
    "Map_visibility_horizon_s:",
    "Map_track_fail_tolerance:",
    "Map_recent_observe_retain_s:",
    "Map_max_replacements_per_frame:",
    "Map_min_replacement_lifetime_s:",
    "Visual_correction_enable:",
    "Visual_update_mode:",
    "Sigma_cam_uv:",
    "Gate_visual_enable:",
    "Gate_visual_nis_threshold:",
    "OF_window_size:",
    "OF_pyramid_max_level:",
    "OF_max_iterations:",
    "OF_termination_epsilon:",
    "OF_forward_backward_enable:",
    "OF_forward_backward_max_error:",
    "OF_min_eigenvalue:",
    "OF_min_corner_ratio:",
    "OF_image_border_margin:",
    "OF_max_tracking_interval_ns:",
    "Feature_target_active_tracks:",
    "Feature_replenishment_threshold:",
    "Feature_max_active_tracks:",
    "Feature_min_distance_px:",
    "Feature_mapped_exclusion_radius_px:",
    "Feature_quality_level:",
    "Feature_grid_columns:",
    "Feature_grid_rows:",
    "Feature_history_max_observations:",
    "Feature_max_detector_candidates:",
    "Feature_max_new_per_frame:",
    "Feature_max_mapped_tracks:",
    "Feature_pending_frame_max:",
    "Feature_map_aware_enable:",
    "Feature_frontend_enable:",
    "OF_navigation_assist_enable:",
    "OF_navigation_assist_fallback_enable:",
    "OF_projection_gate_enable:",
    "OF_projection_max_error_px:",
    "Recovery_enable:",
    "Recovery_max_landmarks_per_frame:",
    "Camera_prior_enable:",
    "Camera_prior_mode:",
    "Camera_event_max_pending:",
    "Camera_prior_max_gap_ns:",
    "ros__parameters:",
  };
  for (const char * k : keys) {
    if (yaml_text.find(k) == std::string::npos) {
      return false;
    }
  }
  if (yaml_text.find("Attitude_update_frequency_Hz: 50") == std::string::npos &&
      yaml_text.find("Attitude_update_frequency_Hz: 50.0") ==
        std::string::npos) {
    return false;
  }
  return true;
}

}  // namespace nam
