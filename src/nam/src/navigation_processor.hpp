#ifndef NAM_NAVIGATION_PROCESSOR_HPP
#define NAM_NAVIGATION_PROCESSOR_HPP

// ROS-independent temporal orchestration (NAM-A2a.6b1 / A2a.6b1b).
// Owns NavigationFilter + estimator clock + per-modality MeasurementScheduler.
// Caller supplies chronologically ordered measurements and a coherent
// initialization set. No async buffer (A2a.6b2a).
//
// Clock semantics: successful predict advances t_filter even if the subsequent
// correction is gated/fails. Frequency-limited / disabled-velocity observations
// never predict. Scheduling and prediction use acquisition timestamps only —
// no wall-clock dependency (execution-speed independence).

#include "camera_time_prior.hpp"
#include "measurement_scheduler.hpp"
#include "nam_config.hpp"
#include "navigation_filter.hpp"
#include "navigation_initialization.hpp"
#include "timestamp.hpp"
#include "timestamped_navigation_measurements.hpp"

#include <cstdint>
#include <limits>
#include <optional>

namespace nam
{

enum class ProcessorStatus
{
  Accepted = 0,
  Gated,
  FrequencyLimited,
  AttitudeRateLimited = FrequencyLimited,  // A2a.6b1 alias
  VelocityAidingDisabled,
  Late,
  ChronologicalViolation,
  InvalidInput,
  PredictionFailure,
  CorrectionFailure,
  Uninitialized,
  AlreadyInitialized
};

struct ProcessorResult
{
  ProcessorStatus status = ProcessorStatus::Uninitialized;
  bool predicted = false;
  double predict_dt_seconds = 0.0;
  std::optional<MeasurementUpdateResult> measurement_result;

  bool accepted() const { return status == ProcessorStatus::Accepted; }
};

struct TemporalDiagnostics
{
  std::uint64_t successful_predictions = 0;
  std::uint64_t failed_predictions = 0;
  double min_predict_dt_s = std::numeric_limits<double>::quiet_NaN();
  double max_predict_dt_s = 0.0;
  double sum_predict_dt_s = 0.0;
  double total_propagated_time_s = 0.0;

  std::uint64_t received_attitude = 0;
  std::uint64_t received_pos_xy = 0;
  std::uint64_t received_pos_xyz = 0;
  std::uint64_t received_altitude = 0;
  std::uint64_t received_velocity = 0;

  std::uint64_t selected_attitude = 0;
  std::uint64_t selected_pos_xy = 0;
  std::uint64_t selected_pos_xyz = 0;
  std::uint64_t selected_altitude = 0;
  std::uint64_t selected_velocity = 0;

  std::uint64_t rate_limited_attitude = 0;
  std::uint64_t rate_limited_pos_xy = 0;
  std::uint64_t rate_limited_pos_xyz = 0;
  std::uint64_t rate_limited_altitude = 0;
  std::uint64_t rate_limited_velocity = 0;

  std::uint64_t disabled_velocity = 0;
  std::uint64_t accepted_attitude = 0;
  std::uint64_t accepted_pos_xy = 0;
  std::uint64_t accepted_pos_xyz = 0;
  std::uint64_t accepted_altitude = 0;
  std::uint64_t accepted_velocity = 0;
  std::uint64_t gated = 0;
  std::uint64_t late = 0;
  std::uint64_t chronological_violations = 0;
  std::uint64_t invalid = 0;
  std::uint64_t correction_failures = 0;
  std::uint64_t same_timestamp_corrections = 0;

  double mean_predict_dt_s() const
  {
    if (successful_predictions == 0) {
      return std::numeric_limits<double>::quiet_NaN();
    }
    return sum_predict_dt_s / static_cast<double>(successful_predictions);
  }
};

class NavigationProcessor
{
public:
  explicit NavigationProcessor(const NamConfig & config = NamConfig::ShippedDefaults());

  const NamConfig & config() const { return config_; }

  bool is_initialized() const { return initialized_; }

  Timestamp estimator_timestamp() const { return t_filter_; }

  NavigationState state() const { return filter_.state(); }

  arma::mat covariance() const { return filter_.covariance(); }

  const TemporalDiagnostics & diagnostics() const { return diag_; }

  const MeasurementScheduler & attitude_scheduler() const { return sched_attitude_; }
  const MeasurementScheduler & scheduler(NavigationMeasurementType t) const;

  ProcessorResult initialize(
    const NavigationInitializationMeasurements & measurements,
    Timestamp init_stamp);

  // Commit a preassembled state/covariance at an explicit epoch (historical
  // init path). Reuses the same clock / scheduler / atomic commitment as
  // measurement-based initialize(). Does not fuse measurements.
  ProcessorResult initialize_from_estimate(
    const NavigationState & state,
    const arma::mat & covariance,
    Timestamp init_stamp);

  ProcessorResult process(const TimestampedNavigationMeasurement & measurement);

  // Authoritative predict to an absolute acquisition/horizon stamp without a
  // measurement correction (cycle tail / alignment helpers). Positive dt only.
  ProcessorResult authoritative_predict_to(Timestamp stamp);

  // Selection helpers for regular-cycle orchestration (do not consume schedule).
  bool is_payload_valid_for_selection(
    const TimestampedNavigationMeasurement & m) const;
  bool is_frequency_eligible(
    NavigationMeasurementType t, Timestamp stamp) const;

  // Causal camera-time prior at acquisition stamp. Temporary mode does not
  // mutate the authoritative filter/clock/schedulers. Committed mode uses
  // ensure_time (same prediction path as navigation observations).
  CameraPriorResult request_camera_prior(
    Timestamp camera_acquisition_stamp,
    const CameraModelConfig & camera_model,
    CameraPriorMode mode = CameraPriorMode::Temporary);

  const NavigationFilter & filter() const { return filter_; }
  NavigationFilter & filter_mutable() { return filter_; }

  // Test / diagnostic access to prediction bookkeeping only.
  TemporalDiagnostics & diagnostics_mutable_for_test() { return diag_; }

private:
  ProcessorResult make_status(ProcessorStatus s) const;

  bool validate_payload_before_predict(
    const TimestampedNavigationMeasurement & m) const;

  MeasurementScheduler & scheduler_mutable(NavigationMeasurementType t);
  double configured_frequency_hz(NavigationMeasurementType t) const;

  void note_rate_limited(NavigationMeasurementType t);
  void note_selected(NavigationMeasurementType t);

  ProcessorResult process_attitude(const TimestampedAttitude & m);
  ProcessorResult process_pos_xy(const TimestampedPositionXy & m);
  ProcessorResult process_pos_xyz(const TimestampedPositionXyz & m);
  ProcessorResult process_altitude(const TimestampedAltitude & m);
  ProcessorResult process_velocity(const TimestampedVelocityWorld & m);

  std::optional<ProcessorResult> ensure_time(Timestamp stamp, bool & predicted,
    double & dt_out);

  void note_predict_success(double dt);
  void note_received(NavigationMeasurementType t);
  void finish_correction(
    ProcessorResult & r, const MeasurementUpdateResult & mur,
    NavigationMeasurementType t, bool same_time);

  NamConfig config_;
  NavigationFilter filter_;
  MeasurementScheduler sched_attitude_;
  MeasurementScheduler sched_pos_xy_;
  MeasurementScheduler sched_pos_xyz_;
  MeasurementScheduler sched_altitude_;
  MeasurementScheduler sched_velocity_;
  TemporalDiagnostics diag_;
  bool initialized_ = false;
  Timestamp t_filter_ = 0;
  Timestamp t_input_watermark_ = 0;
  bool has_input_watermark_ = false;
};

}  // namespace nam

#endif  // NAM_NAVIGATION_PROCESSOR_HPP
