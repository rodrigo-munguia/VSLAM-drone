#ifndef NAM_ESTIMATOR_CYCLE_HPP
#define NAM_ESTIMATOR_CYCLE_HPP

// Regular estimator-cycle selection (NAM-A3.6a.1).
//
// Acquisition-time lattice cycles with latest-eligible ≤1 modality selection.
// Does not own the numerical EKF; NavigationLifecycle executes the plan.
// Camera prior events are interleaved chronologically but do not consume
// navigation modalities. VisualFrame is the authoritative visual correction
// opportunity (NAM-A3.6b); ≤1 latest-eligible per cycle.

#include "camera_time_prior.hpp"
#include "measurement_scheduler.hpp"
#include "timestamp.hpp"
#include "timestamped_navigation_measurements.hpp"

#include <array>
#include <cstdint>
#include <deque>
#include <optional>
#include <vector>

namespace nam
{

enum class EstimatorModality : std::uint8_t
{
  Attitude = 0,
  HorizontalPosition,
  Altitude,
  PositionXYZ,
  Velocity,
  VisualFrame,
  Count
};

inline constexpr std::size_t kEstimatorModalityCount =
  static_cast<std::size_t>(EstimatorModality::Count);

enum class CycleEventKind : std::uint8_t
{
  NavigationCorrection = 0,
  CameraPrior,
  VisualFrame  // authoritative visual correction opportunity (A3.6b)
};

struct CycleEvent
{
  CycleEventKind kind = CycleEventKind::NavigationCorrection;
  Timestamp stamp{0};
  EstimatorModality modality = EstimatorModality::Attitude;
  std::optional<TimestampedNavigationMeasurement> navigation;
  std::optional<CameraEvent> camera;
  // VisualFrame: camera sequence for observation lookup / diagnostics.
  std::uint64_t visual_sequence{0};
  // Diagnostic: expected landmark sub-corrections (tests / mocks).
  std::uint32_t visual_landmark_subcorrections{0};
};

struct EstimatorCyclePlan
{
  Timestamp previous_cycle_end{0};
  Timestamp current_cycle_end{0};
  std::uint64_t cycle_index{0};
  std::vector<CycleEvent> events;
  std::uint64_t superseded_count{0};
  std::uint64_t frequency_ineligible_discarded{0};
  std::uint64_t late_discarded{0};
  bool empty_corrections{true};
};

struct EstimatorCycleDiagnostics
{
  bool armed{false};
  double cycle_frequency_hz{0.0};
  Timestamp period_ns{0};
  Timestamp previous_cycle_end{0};
  Timestamp current_cycle_end{0};
  std::uint64_t cycles_completed{0};
  std::uint64_t empty_cycles{0};
  std::uint64_t catch_up_cycles{0};
  std::uint64_t catch_up_limited{0};
  std::uint64_t selected_attitude{0};
  std::uint64_t selected_horizontal_position{0};
  std::uint64_t selected_altitude{0};
  std::uint64_t selected_position_xyz{0};
  std::uint64_t selected_velocity{0};
  std::uint64_t selected_visual_frame{0};
  std::uint64_t visual_frames_corrected{0};
  std::uint64_t visual_empty_opportunities{0};
  std::uint64_t visual_landmark_corrections{0};
  std::uint64_t camera_time_commits{0};
  std::uint64_t superseded{0};
  std::uint64_t frequency_ineligible_discarded{0};
  std::uint64_t late_discarded{0};
  std::uint64_t camera_events_in_cycles{0};
  std::uint64_t acquisition_alignment_predictions{0};
  std::uint64_t tail_predictions{0};
  std::uint64_t zero_duration_skips{0};
  std::uint64_t repeated_modality_violations{0};
  std::uint64_t positive_duration_predict_failures{0};
  double sum_predict_dt_s{0.0};
  double sum_predict_dt2_s2{0.0};
  double min_predict_dt_s{0.0};
  double max_predict_dt_s{0.0};
  bool have_predict_dt{false};
  std::size_t max_pending_nav{0};
  std::size_t max_pending_camera{0};
};

// Map measurement type → logical modality (VisualFrame has no nav mapping).
EstimatorModality modality_from_measurement_type(NavigationMeasurementType t);

NavigationMeasurementType measurement_type_from_modality(EstimatorModality m);

// Frequency [Hz] → nearest-integer nanosecond period. Returns 0 if invalid.
Timestamp estimator_cycle_period_ns(double frequency_hz);

// Eligibility callback: true if stamp may be selected under the modality
// MeasurementScheduler without yet consuming the schedule opportunity.
using CycleFrequencyEligibleFn =
  bool (*)(const void * ctx, EstimatorModality modality, Timestamp stamp);

class EstimatorCycleOrchestrator
{
public:
  EstimatorCycleOrchestrator() = default;

  bool configure(double cycle_frequency_hz, int max_catch_up);

  bool is_configured() const { return configured_; }

  void arm(Timestamp init_epoch);

  bool is_armed() const { return armed_; }

  Timestamp period_ns() const { return period_ns_; }

  Timestamp previous_cycle_end() const { return previous_cycle_end_; }

  Timestamp current_cycle_end() const { return current_cycle_end_; }

  std::uint64_t cycles_completed() const { return cycles_completed_; }

  // Admit a released navigation observation into pending modality queues.
  // Observations at/before init epoch should be filtered by the caller.
  void admit_navigation(const TimestampedNavigationMeasurement & m);

  void admit_camera(const CameraEvent & event);

  // Admit a VisualFrame correction opportunity (latest-eligible wins per cycle).
  void admit_visual_frame(
    Timestamp acquisition_stamp,
    std::uint64_t frame_sequence,
    std::uint32_t landmark_subcorrections = 0);

  // Backward-compatible test helper (sequence = 0).
  void admit_visual_frame_mock(
    Timestamp acquisition_stamp, std::uint32_t landmark_subcorrections);

  bool is_due(Timestamp finalized_frontier) const;

  // Select ≤1 latest eligible per modality in (previous, current], merge
  // camera/visual events, sort chronologically (nav before camera at equal
  // stamp), discard in-window leftovers, retain future samples, and advance
  // the lattice boundary. Returns nullopt if not due.
  std::optional<EstimatorCyclePlan> finalize_select(
    Timestamp finalized_frontier,
    CycleFrequencyEligibleFn freq_eligible,
    const void * freq_ctx,
    bool (*active_path)(const void * ctx, NavigationMeasurementType t),
    const void * active_ctx,
    bool (*payload_valid)(const void * ctx,
      const TimestampedNavigationMeasurement & m),
    const void * payload_ctx);

  EstimatorCycleDiagnostics diagnostics() const;

  void note_acquisition_prediction(double dt_s);
  void note_tail_prediction(double dt_s);
  void note_zero_duration_skip();
  void note_repeated_modality_violation();
  void note_positive_duration_predict_failure();
  void note_camera_time_commit(double dt_s);
  void note_visual_frame_corrected(std::uint32_t landmark_corrections);
  void note_visual_empty_opportunity();

  void clear_pending();

private:
  struct PendingNav
  {
    TimestampedNavigationMeasurement measurement;
  };

  bool configured_{false};
  bool armed_{false};
  double cycle_frequency_hz_{0.0};
  Timestamp period_ns_{0};
  int max_catch_up_{50};
  Timestamp previous_cycle_end_{0};
  Timestamp current_cycle_end_{0};
  std::uint64_t cycles_completed_{0};

  std::array<std::deque<PendingNav>, kEstimatorModalityCount> queues_{};
  std::deque<CameraEvent> camera_pending_;
  std::deque<CycleEvent> visual_frame_pending_;

  EstimatorCycleDiagnostics diag_{};

  void update_pending_peaks();
  void note_predict_dt(double dt_s);
  static bool event_order_less(const CycleEvent & a, const CycleEvent & b);
};

}  // namespace nam

#endif  // NAM_ESTIMATOR_CYCLE_HPP
