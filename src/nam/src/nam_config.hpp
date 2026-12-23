#ifndef NAM_CONFIG_HPP
#define NAM_CONFIG_HPP

// NAM operational configuration foundation (NAM-A2a.6b0 … A2a.6b2b.1a).
//
// Repository convention: ROS 2 parameter YAML (Pascal_Snake) under
//   src/nam/config/nam_params.yaml  →  share/nam/config/
// File loading via rclcpp declare_parameter is deferred to NAM-A2a.6c.
// This module provides typed defaults matching the shipped YAML, validation,
// and mapping onto existing MotionModelConfig / AccelerationNoiseConfig /
// NavigationInitializationConfig / InnovationGatingConfig.
//
// nam_core remains ROS-independent: no file I/O during predict/correct.
// Measurement APIs still accept full caller-supplied covariances; these
// defaults supply diagonal R when a source does not provide uncertainty.
//
// Permanent rule: new operational parameters must be assessed for config
// exposure. Mathematical tolerances are not automatically operational.

#include "camera_time_prior.hpp"
#include "landmark_index.hpp"
#include "map_management.hpp"
#include "historical_attitude_initialization.hpp"
#include "historical_navigation_collector.hpp"
#include "historical_navigation_initialization.hpp"
#include "historical_position_initialization.hpp"
#include "navigation_filter.hpp"
#include "navigation_initialization.hpp"
#include "navigation_measurement_buffer.hpp"
#include "navigation_measurements.hpp"
#include "navigation_model.hpp"
#include "navigation_process_noise.hpp"
#include "visual_correction.hpp"

#include <armadillo>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>

namespace nam
{

// Default attitude EKF correction rate [Hz] (agreed operational default).
constexpr double kDefaultAttitudeUpdateFrequencyHz = 50.0;

// Nominal regular estimator-cycle frequency [Hz] (NAM-A3.6a.1).
// Governed by the fastest configured active correction frequency under the
// shipped profile (attitude 50 Hz). Distinct from raw AHRS acquisition rate
// and from the numerical prediction count inside a cycle.
constexpr double kDefaultEstimatorCycleFrequencyHz = 50.0;
constexpr int kDefaultEstimatorCycleMaxCatchUp = 50;

// 0 Hz = unlimited (explicit). Positive = nominal max average selection rate.
// Not native sensor rate; not total prediction rate; not an enable/disable flag.
inline bool measurement_frequency_hz_is_valid(double frequency_hz)
{
  if (!std::isfinite(frequency_hz) || frequency_hz < 0.0) {
    return false;
  }
  if (frequency_hz == 0.0) {
    return true;
  }
  const double period_ns_d = (1.0 / frequency_hz) * 1.0e9;
  const double k_max_period_ns =
    static_cast<double>(std::numeric_limits<std::int64_t>::max() / 4);
  return period_ns_d >= 1.0 && period_ns_d <= k_max_period_ns;
}

// Per-modality nominal maximum update frequencies [Hz], acquisition-time.
// Attitude defaults to 50 Hz; others default to unlimited (0).
// Field attitude_update_frequency_hz preserves A2a.6b0/6b1 naming.
struct MeasurementSchedulingConfig
{
  double attitude_update_frequency_hz = kDefaultAttitudeUpdateFrequencyHz;
  double position_xy_update_frequency_hz = 0.0;
  double position_xyz_update_frequency_hz = 0.0;
  double altitude_update_frequency_hz = 0.0;
  double velocity_update_frequency_hz = 0.0;

  bool is_valid() const
  {
    return measurement_frequency_hz_is_valid(attitude_update_frequency_hz) &&
           measurement_frequency_hz_is_valid(position_xy_update_frequency_hz) &&
           measurement_frequency_hz_is_valid(position_xyz_update_frequency_hz) &&
           measurement_frequency_hz_is_valid(altitude_update_frequency_hz) &&
           measurement_frequency_hz_is_valid(velocity_update_frequency_hz);
  }
};

// Compatibility alias (A2a.6b0/6b1).
using AttitudeSchedulingConfig = MeasurementSchedulingConfig;

// Asynchronous buffer (NAM-A2a.6b2a). PROVISIONAL operational defaults —
// not experimentally validated latency / capacity settings.
constexpr double kDefaultMeasurementReorderWindowMs = 40.0;
constexpr std::size_t kDefaultMeasurementBufferMaxSize = 256;

struct MeasurementBufferingConfig
{
  // Acquisition-time reordering tolerance [ms]; nonnegative; 0 = zero-window.
  double Measurement_reorder_window_ms = kDefaultMeasurementReorderWindowMs;
  // Maximum pending observations (count); strictly positive.
  int Measurement_buffer_max_size =
    static_cast<int>(kDefaultMeasurementBufferMaxSize);

  bool is_valid() const;

  // Map to typed buffer config (ns window). Returns nullopt if invalid.
  std::optional<MeasurementBufferConfig> to_buffer_config() const;
};

// File-oriented measurement stddevs (Pascal_Snake keys). Squared once → R.
// Attitude: LOCAL right-composed angular stddevs [rad], not Euler.
struct MeasurementNoiseStddevs
{
  double Sigma_att_x = 0.05;  // rad — PROVISIONAL
  double Sigma_att_y = 0.05;
  double Sigma_att_z = 0.05;

  double Sigma_pos_x = 1.0;   // m — PROVISIONAL
  double Sigma_pos_y = 1.0;
  double Sigma_pos_z = 1.5;

  double Sigma_alt = 1.5;     // m — PROVISIONAL (altitude path)

  double Sigma_vel_x = 0.5;   // m/s — PROVISIONAL
  double Sigma_vel_y = 0.5;
  double Sigma_vel_z = 0.5;

  bool Velocity_aiding_enable = false;

  bool is_valid() const;
};

// Per-measurement NIS gating. Disabled by default (matches estimator policy).
struct MeasurementGatingConfig
{
  InnovationGatingConfig attitude;
  InnovationGatingConfig position_xy;
  InnovationGatingConfig position_xyz;
  InnovationGatingConfig altitude;
  InnovationGatingConfig velocity_world;
  InnovationGatingConfig visual;

  MeasurementGatingConfig()
  {
    attitude.nis_threshold = 7.815;
    position_xy.nis_threshold = 5.991;
    position_xyz.nis_threshold = 7.815;
    altitude.nis_threshold = 3.841;
    velocity_world.nis_threshold = 7.815;
    visual.enabled = false;
    visual.nis_threshold = 9.21034;
  }

  bool is_valid() const
  {
    return attitude.is_valid() && position_xy.is_valid() &&
           position_xyz.is_valid() && altitude.is_valid() &&
           velocity_world.is_valid() && visual.is_valid();
  }
};

struct InitializationStddevs
{
  double Sigma_init_omega = 0.5;           // rad/s — PROVISIONAL
  double Sigma_init_v_unobserved = 2.0;    // m/s — PROVISIONAL

  bool is_valid() const
  {
    return std::isfinite(Sigma_init_omega) &&
           std::isfinite(Sigma_init_v_unobserved) &&
           Sigma_init_omega > 0.0 && Sigma_init_v_unobserved > 0.0;
  }
};

// Historical attitude regression (NAM-A2a.6b2b.1a). PROVISIONAL defaults from
// LocalSLAM Mode 1 references — not operationally calibrated for NAM.
constexpr double kDefaultInitAttitudeHistoryS = 1.0;
constexpr int kDefaultInitAttitudeHistoryMinSamples = 10;
constexpr double kDefaultInitAttitudeHistoryMinSpanS = 0.5;
constexpr double kDefaultInitAttitudeMaxAgeS = 0.1;
constexpr double kDefaultInitAttitudeMaxRelativeRotationRad = 2.8;
// Capacity: ~125 Hz × 1 s window with margin for bursts (~4×).
constexpr int kDefaultInitAttitudeHistoryMaxSamples = 512;

struct HistoricalAttitudeInitializationConfig
{
  double Initialization_attitude_history_s = kDefaultInitAttitudeHistoryS;
  int Initialization_attitude_history_min_samples =
    kDefaultInitAttitudeHistoryMinSamples;
  double Initialization_attitude_history_min_span_s =
    kDefaultInitAttitudeHistoryMinSpanS;
  double Initialization_attitude_max_age_s = kDefaultInitAttitudeMaxAgeS;
  // Operational local-chart limit [rad]; provisional (~160°).
  double Initialization_attitude_max_relative_rotation_rad =
    kDefaultInitAttitudeMaxRelativeRotationRad;
  // Max retained attitude observations (native-rate). PROVISIONAL.
  int Initialization_attitude_history_max_samples =
    kDefaultInitAttitudeHistoryMaxSamples;

  bool is_valid() const;

  std::optional<HistoricalAttitudeConfig> to_historical_attitude_config() const;
};

// Historical position / velocity (NAM-A2a.6b2b.1b). Shared readiness for XYZ,
// XY, and altitude. PROVISIONAL LocalSLAM Mode 1 references.
constexpr double kDefaultInitPositionHistoryS = 3.0;
constexpr int kDefaultInitPositionHistoryMinSamples = 5;
constexpr double kDefaultInitPositionHistoryMinSpanS = 1.0;
constexpr double kDefaultInitPositionMaxAgeS = 0.3;
// Capacity per XYZ / XY / altitude stream: ~25 Hz × 3 s with margin.
constexpr int kDefaultInitPositionHistoryMaxSamples = 256;

struct HistoricalPositionInitializationConfig
{
  double Initialization_position_history_s = kDefaultInitPositionHistoryS;
  int Initialization_position_history_min_samples =
    kDefaultInitPositionHistoryMinSamples;
  double Initialization_position_history_min_span_s =
    kDefaultInitPositionHistoryMinSpanS;
  double Initialization_position_max_age_s = kDefaultInitPositionMaxAgeS;
  // Max retained observations per position stream. PROVISIONAL.
  int Initialization_position_history_max_samples =
    kDefaultInitPositionHistoryMaxSamples;

  bool is_valid() const;

  std::optional<HistoricalPositionConfig> to_historical_position_config() const;
};

// Historical initial uncertainty (NAM-A2a.6b2b.3 Gate A). Stddevs; squared once.
// PROVISIONAL engineering assignments — not calibrated regression covariance.
constexpr double kDefaultSigmaInitAttHistorical = 0.05;  // rad
constexpr double kDefaultSigmaInitPosHistoricalXy = 1.0;  // m
constexpr double kDefaultSigmaInitPosHistoricalZ = 1.5;   // m
constexpr double kDefaultSigmaInitVHistorical = 2.0;      // m/s

struct HistoricalInitializationUncertaintyFileConfig
{
  double Sigma_init_att_historical_x = kDefaultSigmaInitAttHistorical;
  double Sigma_init_att_historical_y = kDefaultSigmaInitAttHistorical;
  double Sigma_init_att_historical_z = kDefaultSigmaInitAttHistorical;
  double Sigma_init_pos_historical_x = kDefaultSigmaInitPosHistoricalXy;
  double Sigma_init_pos_historical_y = kDefaultSigmaInitPosHistoricalXy;
  double Sigma_init_pos_historical_z = kDefaultSigmaInitPosHistoricalZ;
  double Sigma_init_v_historical = kDefaultSigmaInitVHistorical;

  bool is_valid() const;

  HistoricalInitializationUncertaintyConfig to_uncertainty_config(
    double sigma_init_omega) const;
};

// Lifecycle mode / position path (NAM-A2a.6b2b.3 Gate B).
// Initialization_mode: 0 = instantaneous, 1 = historical (shipped default).
// Position_initialization_mode: 0 = XYZ, 1 = XY+altitude (shipped default).
constexpr int kDefaultInitializationMode = 1;
constexpr int kDefaultPositionInitializationMode = 1;
constexpr double kDefaultInitializationSyncToleranceMs = 40.0;

struct AugmentedLandmarkConfig
{
  int Max_landmarks = kDefaultMaxLandmarks;

  bool is_valid() const;
};

// Autonomous delayed triangulation (NAM-A4). Default off until mapping profile.
struct LandmarkInitializationFileConfig
{
  bool Landmark_init_enable = false;
  int Landmark_init_min_observations = 2;
  // NAM-QA baseline (A2a R1 effective): 0.12 m / 5 px (was 0.15 / 4).
  double Landmark_init_min_baseline_m = 0.12;
  double Landmark_init_min_parallax_rad = 0.035;
  double Landmark_init_max_reproj_px = 5.0;
  double Landmark_init_min_depth_m = 0.5;
  double Landmark_init_max_depth_m = 500.0;
  double Landmark_init_sigma_uv = 2.0;
  double Landmark_init_sigma_depth = 1.0;
  int Landmark_init_max_attempts_per_frame = 8;
  int Landmark_init_max_births_per_frame = 4;
  int Camera_pose_history_max = 64;

  // Progressive filtered initialization (NAM-QA-A1 → production baseline).
  bool Landmark_init_progressive_enable = true;
  int Landmark_init_min_valid_estimates = 3;
  double Landmark_init_min_filter_span_s = 0.25;
  double Landmark_init_parallax_tau_s = 0.35;
  double Landmark_init_depth_tau_s = 0.35;
  double Landmark_init_min_filtered_parallax_rad = 0.045;
  double Landmark_init_max_rel_depth_deviation = 0.25;
  double Landmark_init_min_new_baseline_m = 0.05;
  double Landmark_init_min_new_parallax_rad = 0.01;
  // Intentionally permissive (R1); filtered parallax is the primary gate.
  double Landmark_init_max_rel_depth_uncertainty = 5.0;
  // NAM-QA-A1b: defer promotion while estimated horizontal speed is below this.
  // Zero disables. Does not reset progressive filters or retire candidates.
  double Landmark_init_min_velocity_mps = 0.0;
  // NAM-QA-A1c C2: defer promotion while √(ωx²+ωy²) exceeds this [rad/s].
  // Zero disables.
  double Landmark_init_max_tilt_rate_radps = 0.03;
  // NAM-QA-A2a R1: navigation-derived epipolar / pair-depth gates.
  // Zero max_epipolar_sin / max_pair_depth_rel disables each gate.
  double Landmark_init_max_epipolar_sin = 0.035;
  double Landmark_init_min_epipolar_baseline_m = 0.05;
  double Landmark_init_max_pair_depth_rel = 0.0;

  bool is_valid() const
  {
    LandmarkInitializationConfig c = to_init_config();
    return c.is_valid() && Camera_pose_history_max > 0;
  }

  LandmarkInitializationConfig to_init_config() const
  {
    LandmarkInitializationConfig c;
    c.Landmark_init_enable = Landmark_init_enable;
    c.triangulation.min_observations = Landmark_init_min_observations;
    c.triangulation.min_baseline_m = Landmark_init_min_baseline_m;
    c.triangulation.min_parallax_rad = Landmark_init_min_parallax_rad;
    c.triangulation.max_reprojection_error_px = Landmark_init_max_reproj_px;
    c.triangulation.min_depth_m = Landmark_init_min_depth_m;
    c.triangulation.max_depth_m = Landmark_init_max_depth_m;
    c.triangulation.max_epipolar_sin = Landmark_init_max_epipolar_sin;
    c.triangulation.min_epipolar_baseline_m =
      Landmark_init_min_epipolar_baseline_m;
    c.triangulation.max_pair_depth_rel = Landmark_init_max_pair_depth_rel;
    c.Sigma_init_uv = Landmark_init_sigma_uv;
    c.Sigma_init_depth = Landmark_init_sigma_depth;
    c.max_init_attempts_per_frame = Landmark_init_max_attempts_per_frame;
    c.max_grouped_births_per_frame = Landmark_init_max_births_per_frame;
    c.Landmark_init_min_velocity_mps = Landmark_init_min_velocity_mps;
    c.Landmark_init_max_tilt_rate_radps = Landmark_init_max_tilt_rate_radps;
    ProgressiveInitConfig & p = c.progressive;
    p.Progressive_init_enable = Landmark_init_progressive_enable;
    p.min_valid_estimates = Landmark_init_min_valid_estimates;
    p.min_filter_span_s = Landmark_init_min_filter_span_s;
    p.parallax_tau_s = Landmark_init_parallax_tau_s;
    p.depth_tau_s = Landmark_init_depth_tau_s;
    p.min_filtered_parallax_rad = Landmark_init_min_filtered_parallax_rad;
    p.max_rel_depth_deviation = Landmark_init_max_rel_depth_deviation;
    p.min_new_baseline_m = Landmark_init_min_new_baseline_m;
    p.min_new_parallax_rad = Landmark_init_min_new_parallax_rad;
    p.max_rel_depth_uncertainty = Landmark_init_max_rel_depth_uncertainty;
    p.sigma_depth_m = c.Sigma_init_depth;
    p.parallax_sin_floor = c.parallax_sin_floor;
    p.min_depth_m = c.triangulation.min_depth_m;
    p.max_depth_m = c.triangulation.max_depth_m;
    return c;
  }
};

// Bounded map management + soft motion priority (NAM-A5). Capacity itself is
// Max_landmarks. Default off: A4 behavior (initialization stops at capacity).
struct MapManagementFileConfig
{
  bool Map_management_enable = false;
  // Soft detection bias toward newly exposed image cells; never overrides masks.
  bool Motion_priority_enable = false;
  double Map_visibility_horizon_s = 0.4;
  int Map_track_fail_tolerance = 8;
  double Map_recent_observe_retain_s = 3.0;
  int Map_max_replacements_per_frame = 4;
  double Map_min_replacement_lifetime_s = 1.0;

  bool is_valid() const { return to_management_config().is_valid(); }

  MapManagementConfig to_management_config() const
  {
    MapManagementConfig c;
    c.Map_management_enable = Map_management_enable;
    c.Motion_priority_enable = Motion_priority_enable;
    c.Visibility_horizon_s = Map_visibility_horizon_s;
    c.Track_fail_tolerance = Map_track_fail_tolerance;
    c.Recent_observe_retain_s = Map_recent_observe_retain_s;
    c.Max_replacements_per_frame = Map_max_replacements_per_frame;
    c.Min_replacement_lifetime_s = Map_min_replacement_lifetime_s;
    return c;
  }
};

// Visual measurement correction (NAM-A2b.5 / A3.6b). Mapping-only is shipped default.
struct VisualMeasurementFileConfig
{
  // Authoritative VisualFrame EKF corrections (NAM-A3.6b). Opt-in until Gate E.
  // Distinct from Visual_update_mode (0 = MappingOnly, not “off”).
  bool Visual_correction_enable = false;
  // 0 = MappingOnly, 1 = FullState.
  int Visual_update_mode = 0;
  // Pixel stddev [px]; squared once → default R_uv. PROVISIONAL.
  double Sigma_cam_uv = 2.0;

  bool is_valid() const
  {
    return visual_update_mode_is_valid(Visual_update_mode) &&
           std::isfinite(Sigma_cam_uv) && Sigma_cam_uv > 0.0 &&
           std::isfinite(Sigma_cam_uv * Sigma_cam_uv);
  }

  VisualCorrectionConfig to_visual_correction_config(
    const InnovationGatingConfig & visual_gating) const
  {
    VisualCorrectionConfig c;
    c.Visual_update_mode = Visual_update_mode;
    c.Sigma_cam_uv = Sigma_cam_uv;
    c.gating = visual_gating;
    return c;
  }
};

struct NavigationLifecycleConfig
{
  int Initialization_mode = kDefaultInitializationMode;
  int Position_initialization_mode = kDefaultPositionInitializationMode;
  double Initialization_sync_tolerance_ms = kDefaultInitializationSyncToleranceMs;

  bool is_valid() const;

  // Maps Position_initialization_mode → typed path (None if invalid).
  PositionInitializationPath position_path() const;
  bool historical_mode() const { return Initialization_mode == 1; }
  bool instantaneous_mode() const { return Initialization_mode == 0; }
};

// Regular prediction–correction cycle (NAM-A3.6a.1 Gate P/A).
struct EstimatorCycleConfig
{
  // When false: legacy per-measurement chronological dispatch (S0).
  bool Estimator_cycle_enable = true;
  // Nominal lattice frequency [Hz]; must be finite and > 0 when enabled.
  double Estimator_cycle_frequency_Hz = kDefaultEstimatorCycleFrequencyHz;
  // Bound on successive catch-up cycles per release callback.
  int Estimator_cycle_max_catch_up = kDefaultEstimatorCycleMaxCatchUp;

  bool is_valid() const;
};

// Pyramidal Lucas–Kanade optical-flow parameters (NAM-A3.2).
// Consumed by nam_visual::track_optical_flow. Provisional starting values —
// not operationally flight-tuned. OpenCV maxLevel=N means levels 0..N.
struct OpticalFlowConfig
{
  int OF_window_size = 21;                 // square window [px], odd preferred
  int OF_pyramid_max_level = 3;            // OpenCV maxLevel (levels 0..N)
  int OF_max_iterations = 30;
  double OF_termination_epsilon = 0.01;    // OpenCV TermCriteria EPS
  bool OF_forward_backward_enable = true;
  double OF_forward_backward_max_error = 1.0;  // native px; used when FB enabled
  double OF_min_eigenvalue = 0.0001;       // OpenCV minEigThreshold
  // NAM-QA-A2a R1: reject accepted tracks whose destination-patch structure
  // tensor has λ_min/λ_max below this. Zero disables. Evaluated only after
  // forward(/backward) acceptance; uses a small local patch (not a second LK).
  double OF_min_corner_ratio = 0.08;
  int OF_image_border_margin = 5;          // operational border [px]
  // 0 = no limit. Positive: reject frame pairs with Δt larger than this [ns].
  std::int64_t OF_max_tracking_interval_ns = 0;
  // Navigation-assisted LK for mapped tracks (NAM-A3.4b). Default off until
  // matched experiments justify promotion.
  bool OF_navigation_assist_enable = false;
  bool OF_navigation_assist_fallback_enable = false;
  bool OF_projection_gate_enable = false;
  double OF_projection_max_error_px = 8.0;  // heuristic when gate enabled

  bool is_valid() const;
  // Image-dimension compatibility (border + window).
  bool is_compatible_with_image(int width, int height) const;
};

// Candidate feature detection / replenishment (NAM-A3.3). Soft population
// targets — never override exclusion masks. Distinct from Max_landmarks.
struct FeatureManagementConfig
{
  int Feature_target_active_tracks = 150;
  int Feature_replenishment_threshold = 100;
  int Feature_max_active_tracks = 200;
  int Feature_min_distance_px = 10;
  int Feature_mapped_exclusion_radius_px = 20;
  double Feature_quality_level = 0.01;
  int Feature_grid_columns = 5;
  int Feature_grid_rows = 3;
  int Feature_history_max_observations = 128;
  int Feature_max_detector_candidates = 400;
  int Feature_max_new_per_frame = 50;
  bool Feature_frontend_enable = false;  // production candidate tracking
  // Mapped-track bound (NAM-A3.4b); applies to active and to lost tracks.
  int Feature_max_mapped_tracks = 100;
  // Bounded pending frames for chronological geometry-dependent release.
  int Feature_pending_frame_max = 64;
  // Map-aware orchestration: prior → project → track → mask → detect.
  bool Feature_map_aware_enable = false;

  bool is_valid() const;
};

// Selective descriptor recovery of lost mapped landmarks (NAM-A3.5).
// Experimental defaults — Recovery_enable remains false until validated.
struct MappedRecoveryConfig
{
  bool Recovery_enable = false;
  int Recovery_max_landmarks_per_frame = 10;
  double Recovery_retry_interval_s = 0.2;
  double Recovery_max_search_radius_px = 40.0;
  double Recovery_min_search_radius_px = 8.0;
  double Recovery_nis_threshold = 9.21034;  // χ² 2-dof ~99%
  int Recovery_max_candidates_per_region = 20;
  int Recovery_descriptor_max_distance = 50;
  double Recovery_descriptor_ratio = 0.8;
  // Defer recovery when ellipse half-axis exceeds this multiple of max radius.
  double Recovery_max_uncertainty_radius_px = 80.0;
  int Recovery_descriptor_border_margin_px = 16;
  // Conservative support-region margin around target mask [px].
  int Recovery_target_support_margin_px = 16;

  bool is_valid() const;
};

struct NamConfig
{
  MotionModelConfig motion;
  AccelerationNoiseConfig process_noise;
  MeasurementNoiseStddevs measurements;
  InitializationStddevs initialization;
  HistoricalAttitudeInitializationConfig historical_attitude;
  HistoricalPositionInitializationConfig historical_position;
  HistoricalInitializationUncertaintyFileConfig historical_uncertainty;
  NavigationLifecycleConfig lifecycle;
  EstimatorCycleConfig estimator_cycle;
  MeasurementGatingConfig gating;
  // Per-modality frequencies (field name retained from A2a.6b0/6b1).
  MeasurementSchedulingConfig attitude_scheduling;
  MeasurementBufferingConfig measurement_buffering;
  AugmentedLandmarkConfig augmented_landmarks;
  LandmarkInitializationFileConfig landmark_initialization;
  MapManagementFileConfig map_management;
  VisualMeasurementFileConfig visual_measurement;
  OpticalFlowConfig optical_flow;
  FeatureManagementConfig feature_management;
  CameraPriorConfig camera_time_prior;
  MappedRecoveryConfig mapped_recovery;

  MeasurementSchedulingConfig & measurement_scheduling()
  {
    return attitude_scheduling;
  }
  const MeasurementSchedulingConfig & measurement_scheduling() const
  {
    return attitude_scheduling;
  }

  static NamConfig ShippedDefaults();

  bool is_valid() const;

  MotionModelConfig motion_config() const { return motion; }
  AccelerationNoiseConfig noise_config() const { return process_noise; }
  NavigationInitializationConfig initialization_config() const;
  MeasurementSchedulingConfig scheduling_config() const
  {
    return attitude_scheduling;
  }
  MeasurementBufferConfig buffer_config() const;
  HistoricalAttitudeConfig historical_attitude_config() const;
  HistoricalPositionConfig historical_position_config() const;
  HistoricalNavigationCollectorConfig historical_collector_config() const;
  HistoricalInitializationUncertaintyConfig
  historical_initialization_uncertainty_config() const;

  arma::mat::fixed<3, 3> default_attitude_R_theta() const;
  arma::mat::fixed<2, 2> default_position_R_xy() const;
  arma::mat::fixed<3, 3> default_position_R_xyz() const;
  double default_altitude_variance() const;
  arma::mat::fixed<3, 3> default_velocity_R_v() const;

  // Consumed by NavigationFilter landmark capacity checks.
  std::size_t max_landmarks() const;

  VisualCorrectionConfig visual_correction_config() const;
};

enum class NamConfigStatus
{
  Ok = 0,
  Invalid
};

NamConfigStatus validate_nam_config(const NamConfig & config);
bool assign_nam_config(NamConfig & destination, const NamConfig & candidate);
std::string nam_params_yaml_filename();
bool nam_params_yaml_contains_required_keys(const std::string & yaml_text);

}  // namespace nam

#endif  // NAM_CONFIG_HPP
