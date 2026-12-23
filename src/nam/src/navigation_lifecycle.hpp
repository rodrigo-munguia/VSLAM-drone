#ifndef NAM_NAVIGATION_LIFECYCLE_HPP
#define NAM_NAVIGATION_LIFECYCLE_HPP

// Integrated navigation initialization lifecycle (NAM-A2a.6b2b.3 Gate B).
//
// Owns NavigationMeasurementBuffer, HistoricalNavigationCollector, and
// NavigationProcessor. Pre-activation: buffer → collector (native-rate
// attitude). Post-activation: buffer → processor with t > t0 and active
// position path only. No wall-clock; serialized caller access.
//
// Initialization_mode 0 = instantaneous; 1 = historical (shipped default).
// Position_initialization_mode 0 = XYZ; 1 = XY+altitude (shipped default).

#include "camera_model.hpp"
#include "camera_time_prior.hpp"
#include "estimator_cycle.hpp"
#include "historical_navigation_collector.hpp"
#include "historical_navigation_initialization.hpp"
#include "nam_config.hpp"
#include "navigation_measurement_buffer.hpp"
#include "navigation_processor.hpp"
#include "visual_frame_observations.hpp"

#include <array>
#include <cstdint>
#include <optional>
#include <vector>

namespace nam
{

enum class LifecyclePhase
{
  Collecting = 0,
  ActivationPending,
  Initialized
};

enum class ActivationRequestStatus
{
  AcceptedPending = 0,
  InitializedNow,
  AlreadyInitialized,
  InvalidConfig,
  Failed
};

enum class LifecycleSubmitStatus
{
  Ok = 0,
  BufferRejected,
  CollectorRejected,
  ProcessorRejected,
  InactivePathSkipped,
  InitBoundaryExcluded,
  NotInitialized,
  InvalidInput
};

struct LifecycleSubmitResult
{
  LifecycleSubmitStatus status = LifecycleSubmitStatus::InvalidInput;
  BufferAdmitStatus buffer_status = BufferAdmitStatus::InvalidInput;
  std::size_t released_count{0};
  std::size_t dispatched_to_processor{0};
  std::size_t excluded_at_init_boundary{0};
  std::size_t inactive_path_skipped{0};
  std::optional<ProcessorResult> last_processor_result;
  bool initialization_committed{false};
};

struct LifecycleActivationResult
{
  ActivationRequestStatus status = ActivationRequestStatus::InvalidConfig;
  LifecyclePhase phase = LifecyclePhase::Collecting;
  HistoricalReadinessStatus historical_readiness =
    HistoricalReadinessStatus::InvalidRequest;
  InitializationReadiness instantaneous_readiness =
    InitializationReadiness::InvalidInput;
  Timestamp committed_t0{0};
  bool has_committed_t0{false};
};

struct LifecycleDiagnostics
{
  LifecyclePhase phase = LifecyclePhase::Collecting;
  int initialization_mode{1};
  PositionInitializationPath position_path = PositionInitializationPath::None;
  bool activation_requested{false};
  std::uint64_t activation_requests{0};
  std::uint64_t initialization_attempts{0};
  std::uint64_t initialization_successes{0};
  std::uint64_t initialization_failures{0};
  std::uint64_t pre_init_released{0};
  std::uint64_t post_init_dispatched{0};
  std::uint64_t excluded_at_init_boundary{0};
  std::uint64_t inactive_path_skipped{0};
  Timestamp committed_t0{0};
  bool has_committed_t0{false};
  HistoricalReadinessStatus last_historical_readiness =
    HistoricalReadinessStatus::InvalidRequest;
  InitializationReadiness last_instantaneous_readiness =
    InitializationReadiness::InvalidInput;
  CameraPriorDiagnostics camera_prior;
  EstimatorCycleDiagnostics estimator_cycle;
};

class NavigationLifecycle
{
public:
  explicit NavigationLifecycle(const NamConfig & config = NamConfig::ShippedDefaults());

  const NamConfig & config() const { return config_; }

  LifecyclePhase phase() const { return phase_; }

  bool is_initialized() const { return phase_ == LifecyclePhase::Initialized; }

  bool has_initialization_timestamp() const { return has_t0_; }

  Timestamp initialization_timestamp() const { return t0_; }

  Timestamp estimator_timestamp() const
  {
    return processor_.estimator_timestamp();
  }

  NavigationState state() const { return processor_.state(); }

  arma::mat covariance() const { return processor_.covariance(); }

  LifecycleSubmitResult submit(const TimestampedNavigationMeasurement & observation);

  LifecycleActivationResult request_activation();

  BufferAdvanceResult advance_watermark(Timestamp stamp);

  BufferAdvanceResult flush();

  // Admit a camera acquisition event (metadata only). When the navigation
  // watermark frontier reaches the acquisition stamp, a camera-time prior is
  // produced after same-epoch navigation corrections (nav before camera).
  CameraEventAdmitResult admit_camera_event(
    const CameraEvent & event, const CameraModelConfig & camera_model);

  // Direct prior request against the current estimator (no event queue).
  // Prefer admit_camera_event for production chronological integration.
  CameraPriorResult request_camera_prior_direct(
    Timestamp camera_acquisition_stamp,
    const CameraModelConfig & camera_model);

  LifecycleDiagnostics diagnostics() const;

  const NavigationMeasurementBuffer & buffer() const { return buffer_; }
  const HistoricalNavigationCollector & collector() const { return collector_; }
  const NavigationProcessor & processor() const { return processor_; }
  const CameraEventBuffer & camera_events() const { return camera_events_; }
  const EstimatorCycleOrchestrator & estimator_cycle() const
  {
    return cycle_orch_;
  }
  const std::optional<CameraPriorResult> & last_camera_prior() const
  {
    return last_camera_prior_;
  }
  const CameraModelConfig * active_camera_model() const
  {
    return have_camera_model_ ? &camera_model_ : nullptr;
  }

  // Test / diagnostic: admit a VisualFrame scheduling mock into the cycle.
  void admit_visual_frame_mock_for_test(
    Timestamp acquisition_stamp, std::uint32_t landmark_subcorrections);

  // Production: admit a VisualFrame correction opportunity (sequence-keyed).
  void admit_visual_frame_opportunity(
    Timestamp acquisition_stamp, std::uint64_t frame_sequence);

  // Optional hooks (nam_ros): FE after temporary prior; supply observations.
  using CameraPriorAssociationFn =
    void (*)(void * ctx, const CameraPriorResult & prior);
  using FillVisualObservationsFn = bool (*)(
    void * ctx,
    Timestamp acquisition_stamp,
    std::uint64_t frame_sequence,
    VisualFrameObservations & out);
  // Called after VisualFrame correction (or empty opportunity) at authoritative t_c.
  using AfterVisualFrameFn = void (*)(
    void * ctx, Timestamp acquisition_stamp, std::uint64_t frame_sequence);

  // Per-observation outcome of a non-empty VisualFrame correction, called
  // before AfterVisualFrameFn (NAM-A5 map management).
  using VisualCorrectionResultFn = void (*)(
    void * ctx, const VisualFrameObservations & frame,
    const VisualFrameCorrectionResult & result);

  void set_visual_frame_hooks(
    CameraPriorAssociationFn on_camera_prior,
    FillVisualObservationsFn fill_observations,
    void * ctx,
    AfterVisualFrameFn after_visual = nullptr,
    VisualCorrectionResultFn on_correction_result = nullptr);

  NavigationProcessor & processor_mutable() { return processor_; }

private:
  NamConfig config_;
  NavigationMeasurementBuffer buffer_;
  HistoricalNavigationCollector collector_;
  NavigationProcessor processor_;
  CameraEventBuffer camera_events_;
  EstimatorCycleOrchestrator cycle_orch_;

  LifecyclePhase phase_{LifecyclePhase::Collecting};
  bool activation_requested_{false};
  bool has_t0_{false};
  Timestamp t0_{0};
  bool historical_storage_released_{false};
  bool cycle_enabled_{false};

  CameraModelConfig camera_model_{};
  bool have_camera_model_{false};
  std::optional<CameraPriorResult> last_camera_prior_;

  LifecycleDiagnostics diag_{};

  // Per-cycle modality consumption tracking for invariant checks.
  std::array<bool, kEstimatorModalityCount> cycle_modality_consumed_{};

  CameraPriorAssociationFn on_camera_prior_fn_{nullptr};
  FillVisualObservationsFn fill_visual_obs_fn_{nullptr};
  AfterVisualFrameFn after_visual_fn_{nullptr};
  VisualCorrectionResultFn visual_correction_result_fn_{nullptr};
  void * visual_hook_ctx_{nullptr};

  bool is_active_position_type(NavigationMeasurementType t) const;
  Timestamp sync_tolerance_ns() const;

  // Process a complete released batch under the trusted finalized frontier.
  void handle_released_batch(
    const std::vector<TimestampedNavigationMeasurement> & batch,
    Timestamp finalized_frontier,
    LifecycleSubmitResult & result);

  void dispatch_nav_measurement(
    const TimestampedNavigationMeasurement & m,
    LifecycleSubmitResult & result);

  void dispatch_legacy_interleaved(
    const std::vector<TimestampedNavigationMeasurement> & batch,
    Timestamp finalized_frontier,
    LifecycleSubmitResult & result,
    bool skip_at_or_before_t0);

  void admit_released_to_cycle(
    const std::vector<TimestampedNavigationMeasurement> & batch,
    Timestamp finalized_frontier,
    LifecycleSubmitResult & result,
    bool skip_at_or_before_t0);

  void run_due_cycles(
    Timestamp finalized_frontier, LifecycleSubmitResult & result);

  bool execute_cycle_plan(
    const EstimatorCyclePlan & plan, LifecycleSubmitResult & result);

  std::vector<CameraPriorResult> release_camera_priors_through(
    Timestamp frontier);

  CameraPriorResult materialize_camera_prior(const CameraEvent & event);

  bool try_commit_initialization(Timestamp finalized_frontier);

  bool try_commit_historical(Timestamp finalized_frontier);
  bool try_commit_instantaneous(Timestamp finalized_frontier);

  bool build_instantaneous_measurements(
    Timestamp candidate,
    NavigationInitializationMeasurements & out) const;

  void release_historical_storage_after_init();

  void arm_estimator_cycle_after_init();
};

}  // namespace nam

#endif  // NAM_NAVIGATION_LIFECYCLE_HPP
