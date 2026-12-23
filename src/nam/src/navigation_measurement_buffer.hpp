#ifndef NAM_NAVIGATION_MEASUREMENT_BUFFER_HPP
#define NAM_NAVIGATION_MEASUREMENT_BUFFER_HPP

// Bounded asynchronous navigation measurement buffer (NAM-A2a.6b2a).
//
// Accepts observations that may arrive out of acquisition-time order and
// releases them chronologically under a monotonic finalized watermark:
//
//   t_watermark = max(previous, t_latest - tau_reorder)
//
// Inclusive frontier: stamp <= t_watermark is finalized (eligible for release;
// later arrivals at or before that stamp are late).
//
// Does not own an estimator. Does not predict. Serialized caller access only.
// Acquisition-time reordering window ≠ wall-clock processing delay.
//
// Overflow: reject new (no silent eviction). Duplicates: pending identity map;
// finalized frontier prevents re-delivery at the same stamp without unbounded
// identity history.

#include "timestamp.hpp"
#include "timestamped_navigation_measurements.hpp"

#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <unordered_map>
#include <utility>
#include <vector>

namespace nam
{

struct MeasurementBufferConfig
{
  // Acquisition-time reordering tolerance [ns]. Zero is valid.
  Timestamp reorder_window_ns{0};
  // Maximum pending observations (strictly positive).
  std::size_t max_pending{256};

  bool is_valid() const
  {
    if (max_pending == 0) {
      return false;
    }
    if (!timestamp_in_domain(reorder_window_ns) || reorder_window_ns < 0) {
      return false;
    }
    return true;
  }
};

enum class BufferAdmitStatus
{
  Admitted = 0,
  Duplicate,
  Late,
  IdentityConflict,
  Overflow,
  InvalidInput
};

struct BufferAdmitResult
{
  BufferAdmitStatus status = BufferAdmitStatus::InvalidInput;
  // Chronologically ordered observations released by this operation
  // (insert / advance / flush). Empty if nothing became eligible.
  std::vector<TimestampedNavigationMeasurement> released;

  bool admitted() const { return status == BufferAdmitStatus::Admitted; }
};

struct BufferAdvanceResult
{
  bool accepted = false;  // false if invalid or would move watermark backward
  std::vector<TimestampedNavigationMeasurement> released;
};

struct BufferDiagnostics
{
  std::uint64_t received = 0;
  std::uint64_t admitted = 0;
  std::uint64_t released = 0;
  std::uint64_t duplicate = 0;
  std::uint64_t late = 0;
  std::uint64_t identity_conflict = 0;
  std::uint64_t invalid = 0;
  std::uint64_t overflow = 0;
  std::uint64_t watermark_advances = 0;
  std::uint64_t flush_operations = 0;
  std::size_t max_pending = 0;

  // Acquisition-time lateness for late rejects (ns); NaN semantics via optional.
  Timestamp max_late_by_ns{0};
  bool has_late_sample = false;
};

class NavigationMeasurementBuffer
{
public:
  explicit NavigationMeasurementBuffer(
    const MeasurementBufferConfig & config = MeasurementBufferConfig{});

  const MeasurementBufferConfig & config() const { return config_; }

  // Optional: set finalized frontier before ordinary admissions (e.g. init epoch).
  // Rejects if pending nonempty or if stamp invalid. Monotonic thereafter.
  bool set_initial_frontier(Timestamp stamp);

  BufferAdmitResult insert(const TimestampedNavigationMeasurement & observation);

  BufferAdvanceResult advance_watermark(Timestamp stamp);

  // Nonterminal flush: finalize through max(current watermark, latest admitted
  // stamp) and release all pending. Empty flush is a no-op on content.
  BufferAdvanceResult flush();

  std::size_t pending_size() const { return pending_.size(); }

  const BufferDiagnostics & diagnostics() const { return diag_; }

  bool has_watermark() const { return has_watermark_; }

  Timestamp watermark() const { return t_watermark_; }

  bool has_latest_admitted() const { return has_latest_; }

  Timestamp latest_admitted_stamp() const { return t_latest_; }

private:
  struct PendingEntry
  {
    TimestampedNavigationMeasurement measurement;
    std::uint64_t insert_seq{0};
  };

  struct IdentityHash
  {
    std::size_t operator()(const MeasurementIdentity & id) const noexcept
    {
      // Splitmix-style combine
      const std::uint64_t x =
        id.source_id * 0x9e3779b97f4a7c15ULL + id.observation_id;
      return static_cast<std::size_t>(x ^ (x >> 32));
    }
  };

  static bool pending_less(const PendingEntry & a, const PendingEntry & b);

  bool try_update_watermark_from_latest();
  std::vector<TimestampedNavigationMeasurement> release_eligible();
  void note_pending_peak();

  MeasurementBufferConfig config_;
  std::deque<PendingEntry> pending_;  // sorted by (stamp, insert_seq)
  std::unordered_map<MeasurementIdentity, std::size_t, IdentityHash>
    pending_by_identity_;  // identity → index hint not used; presence only

  Timestamp t_watermark_{0};
  bool has_watermark_ = false;
  Timestamp t_latest_{0};
  bool has_latest_ = false;
  std::uint64_t next_insert_seq_{0};
  BufferDiagnostics diag_;
};

}  // namespace nam

#endif  // NAM_NAVIGATION_MEASUREMENT_BUFFER_HPP
