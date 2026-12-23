#ifndef NAM_HISTORICAL_NAVIGATION_COLLECTOR_HPP
#define NAM_HISTORICAL_NAVIGATION_COLLECTOR_HPP

// Bounded historical navigation measurement collector (NAM-A2a.6b2b.2).
//
// Consumes chronologically released observations (typically from
// NavigationMeasurementBuffer) and retains independent bounded histories for
// attitude, XYZ, XY and altitude. Invokes the validated historical math kernels
// at an explicitly supplied candidate epoch.
//
// Does not own NavigationFilter / NavigationProcessor. Does not reorder async
// arrivals. Does not apply AttitudeScheduler (native-rate attitude retention).
// Readiness does not initialize or activate an estimator.
//
// Chronological input contract: nondecreasing acquisition stamps across all
// streams; strictly increasing stamps within each stream. One authoritative
// source_id per stream (first-bound). Serialized caller access only.

#include "historical_attitude_initialization.hpp"
#include "historical_position_initialization.hpp"
#include "navigation_initialization.hpp"
#include "timestamp.hpp"
#include "timestamped_navigation_measurements.hpp"

#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <vector>

namespace nam
{

struct HistoricalNavigationCollectorConfig
{
  HistoricalAttitudeConfig attitude;
  HistoricalPositionConfig position;
  // Max retained observations per stream. Attitude uses attitude_max_samples;
  // each of XYZ / XY / altitude uses position_max_samples independently.
  std::size_t attitude_max_samples{512};
  std::size_t position_max_samples{256};
  // When true, retain the latest valid direct world-velocity observation.
  // Does not affect historical position regression.
  bool velocity_aiding_enable{false};

  bool is_valid() const;
};

enum class CollectorAdmitStatus
{
  Admitted = 0,
  InvalidInput,
  ChronologicalViolation,
  DuplicateIdentity,
  SameTimestamp,
  SourceConflict,
  // Direct velocity ignored when velocity aiding is disabled (not an error).
  VelocityIgnored
};

enum class HistoricalReadinessStatus
{
  Ready = 0,
  InvalidRequest,
  UnsupportedCandidateEpoch,
  InsufficientHistory,
  KernelFailure
};

struct HistoricalStreamDiagnostics
{
  std::uint64_t received{0};
  std::uint64_t admitted{0};
  std::uint64_t invalid{0};
  std::uint64_t duplicate_identity{0};
  std::uint64_t same_timestamp{0};
  std::uint64_t source_conflict{0};
  std::uint64_t chronological_violation{0};
  std::uint64_t time_evictions{0};
  std::uint64_t capacity_evictions{0};
  std::size_t retained{0};
  std::size_t max_retained{0};
  Timestamp oldest_stamp{0};
  Timestamp newest_stamp{0};
  bool has_span{false};
  double retained_span_s{0.0};
};

struct HistoricalCollectionDiagnostics
{
  HistoricalStreamDiagnostics attitude;
  HistoricalStreamDiagnostics position_xyz;
  HistoricalStreamDiagnostics position_xy;
  HistoricalStreamDiagnostics altitude;
  std::uint64_t velocity_received{0};
  std::uint64_t velocity_retained_updates{0};
  std::uint64_t velocity_ignored{0};
  std::uint64_t velocity_invalid{0};
  bool has_collection_reference{false};
  Timestamp collection_reference{0};
  std::uint64_t frontier_advances{0};
};

struct HistoricalReadinessResult
{
  HistoricalReadinessStatus status = HistoricalReadinessStatus::InvalidRequest;
  Timestamp candidate{0};
  PositionInitializationPath position_path = PositionInitializationPath::None;
  Timestamp collection_reference{0};
  Timestamp finalized_frontier{0};
  bool has_collection_reference{false};

  HistoricalAttitudeResult attitude;
  HistoricalPositionXyzResult position_xyz;
  HistoricalSplitPositionResult split_position;
  // Populated via try_assemble_complete only when split path is complete_ok.
  bool has_assembled_translation{false};
  HistoricalTranslationEstimate assembled_translation;

  std::optional<TimestampedAttitude> latest_attitude;
  std::optional<TimestampedPositionXyz> latest_position_xyz;
  std::optional<TimestampedPositionXy> latest_position_xy;
  std::optional<TimestampedAltitude> latest_altitude;
  std::optional<TimestampedVelocityWorld> latest_velocity;

  bool complete_ready() const
  {
    return status == HistoricalReadinessStatus::Ready;
  }
};

class HistoricalNavigationCollector
{
public:
  explicit HistoricalNavigationCollector(
    const HistoricalNavigationCollectorConfig & config);

  const HistoricalNavigationCollectorConfig & config() const { return config_; }

  CollectorAdmitStatus admit(const TimestampedNavigationMeasurement & observation);

  // Deliver a complete chronologically released batch (e.g. buffer.released).
  // Returns the first non-Admitted / non-VelocityIgnored status if any;
  // otherwise Admitted. Partial admits from earlier batch elements are kept.
  CollectorAdmitStatus admit_batch(
    const std::vector<TimestampedNavigationMeasurement> & batch);

  // Monotonic acquisition-time frontier advance without fabricating samples.
  // Prunes inactive histories. Does not evaluate readiness or touch estimators.
  bool advance_collection_frontier(Timestamp stamp);

  // Evaluate historical readiness. Candidate must equal the current collection
  // reference epoch and be <= finalized_frontier (narrow supported domain).
  // Does not consume or clear histories. Does not activate an estimator.
  HistoricalReadinessResult evaluate_readiness(
    Timestamp candidate,
    PositionInitializationPath position_path,
    Timestamp finalized_frontier) const;

  void clear();

  HistoricalCollectionDiagnostics diagnostics() const;

  bool has_collection_reference() const { return has_collection_reference_; }
  Timestamp collection_reference() const { return collection_reference_; }

  std::size_t attitude_size() const { return attitude_.size(); }
  std::size_t position_xyz_size() const { return xyz_.size(); }
  std::size_t position_xy_size() const { return xy_.size(); }
  std::size_t altitude_size() const { return altitude_.size(); }

  const std::deque<TimestampedAttitude> & attitude_history() const
  {
    return attitude_;
  }
  const std::deque<TimestampedPositionXyz> & position_xyz_history() const
  {
    return xyz_;
  }
  const std::deque<TimestampedPositionXy> & position_xy_history() const
  {
    return xy_;
  }
  const std::deque<TimestampedAltitude> & altitude_history() const
  {
    return altitude_;
  }

private:
  HistoricalNavigationCollectorConfig config_;

  std::deque<TimestampedAttitude> attitude_;
  std::deque<TimestampedPositionXyz> xyz_;
  std::deque<TimestampedPositionXy> xy_;
  std::deque<TimestampedAltitude> altitude_;
  std::optional<TimestampedVelocityWorld> latest_velocity_;

  bool has_last_input_{false};
  Timestamp last_input_stamp_{0};
  bool has_collection_reference_{false};
  Timestamp collection_reference_{0};

  bool has_attitude_source_{false};
  std::uint64_t attitude_source_{0};
  bool has_xyz_source_{false};
  std::uint64_t xyz_source_{0};
  bool has_xy_source_{false};
  std::uint64_t xy_source_{0};
  bool has_altitude_source_{false};
  std::uint64_t altitude_source_{0};
  bool has_velocity_source_{false};
  std::uint64_t velocity_source_{0};

  HistoricalStreamDiagnostics diag_att_{};
  HistoricalStreamDiagnostics diag_xyz_{};
  HistoricalStreamDiagnostics diag_xy_{};
  HistoricalStreamDiagnostics diag_alt_{};
  std::uint64_t velocity_received_{0};
  std::uint64_t velocity_retained_updates_{0};
  std::uint64_t velocity_ignored_{0};
  std::uint64_t velocity_invalid_{0};
  std::uint64_t frontier_advances_{0};

  void note_collection_reference(Timestamp stamp);
  void prune_all_to_reference();
  void refresh_stream_span(HistoricalStreamDiagnostics & d, bool empty,
    Timestamp oldest, Timestamp newest) const;

  CollectorAdmitStatus admit_attitude(const TimestampedAttitude & obs);
  CollectorAdmitStatus admit_xyz(const TimestampedPositionXyz & obs);
  CollectorAdmitStatus admit_xy(const TimestampedPositionXy & obs);
  CollectorAdmitStatus admit_altitude(const TimestampedAltitude & obs);
  CollectorAdmitStatus admit_velocity(const TimestampedVelocityWorld & obs);
};

}  // namespace nam

#endif  // NAM_HISTORICAL_NAVIGATION_COLLECTOR_HPP
