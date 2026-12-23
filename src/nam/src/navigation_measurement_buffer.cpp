#include "navigation_measurement_buffer.hpp"

#include <algorithm>
#include <limits>

namespace nam
{

namespace
{

bool safe_subtract_ns(Timestamp newer_or_equal, Timestamp window, Timestamp & out)
{
  // out = newer_or_equal - window, with domain checks; clamps conceptually via fail.
  if (!timestamp_in_domain(newer_or_equal) || !timestamp_in_domain(window)) {
    return false;
  }
  if (window < 0) {
    return false;
  }
  // Avoid underflow into invalid domain representation.
  if (newer_or_equal < kTimestampMin + window) {
    out = kTimestampMin;
    return true;
  }
  out = newer_or_equal - window;
  return timestamp_in_domain(out);
}

}  // namespace

NavigationMeasurementBuffer::NavigationMeasurementBuffer(
  const MeasurementBufferConfig & config)
: config_(config)
{
}

bool NavigationMeasurementBuffer::pending_less(
  const PendingEntry & a, const PendingEntry & b)
{
  const Timestamp sa = measurement_stamp(a.measurement);
  const Timestamp sb = measurement_stamp(b.measurement);
  if (sa != sb) {
    return sa < sb;
  }
  return a.insert_seq < b.insert_seq;
}

void NavigationMeasurementBuffer::note_pending_peak()
{
  diag_.max_pending = std::max(diag_.max_pending, pending_.size());
}

bool NavigationMeasurementBuffer::set_initial_frontier(Timestamp stamp)
{
  if (!pending_.empty()) {
    return false;
  }
  if (!timestamp_in_domain(stamp)) {
    return false;
  }
  if (has_watermark_ && stamp < t_watermark_) {
    return false;
  }
  t_watermark_ = stamp;
  has_watermark_ = true;
  return true;
}

bool NavigationMeasurementBuffer::try_update_watermark_from_latest()
{
  if (!has_latest_) {
    return false;
  }
  Timestamp candidate = 0;
  if (!safe_subtract_ns(t_latest_, config_.reorder_window_ns, candidate)) {
    return false;
  }
  if (!has_watermark_ || candidate > t_watermark_) {
    t_watermark_ = candidate;
    has_watermark_ = true;
    return true;
  }
  return false;
}

std::vector<TimestampedNavigationMeasurement>
NavigationMeasurementBuffer::release_eligible()
{
  std::vector<TimestampedNavigationMeasurement> out;
  if (!has_watermark_) {
    return out;
  }
  while (!pending_.empty()) {
    const Timestamp stamp = measurement_stamp(pending_.front().measurement);
    if (stamp > t_watermark_) {
      break;
    }
    const MeasurementIdentity id =
      measurement_identity(pending_.front().measurement);
    out.push_back(std::move(pending_.front().measurement));
    pending_.pop_front();
    pending_by_identity_.erase(id);
    ++diag_.released;
  }
  return out;
}

BufferAdmitResult NavigationMeasurementBuffer::insert(
  const TimestampedNavigationMeasurement & observation)
{
  BufferAdmitResult result;
  ++diag_.received;

  const Timestamp stamp = measurement_stamp(observation);
  if (!timestamp_in_domain(stamp)) {
    ++diag_.invalid;
    result.status = BufferAdmitStatus::InvalidInput;
    return result;
  }

  // Late vs existing finalized frontier (checked BEFORE this observation
  // updates latest / watermark).
  if (has_watermark_ && stamp <= t_watermark_) {
    ++diag_.late;
    const Timestamp late_by = t_watermark_ - stamp;
    if (!diag_.has_late_sample || late_by > diag_.max_late_by_ns) {
      diag_.max_late_by_ns = late_by;
    }
    diag_.has_late_sample = true;
    result.status = BufferAdmitStatus::Late;
    return result;
  }

  const MeasurementIdentity id = measurement_identity(observation);
  const auto id_it = pending_by_identity_.find(id);
  if (id_it != pending_by_identity_.end()) {
    // Find pending entry with this identity.
    for (const auto & e : pending_) {
      if (measurement_identity(e.measurement) == id) {
        const Timestamp existing_stamp = measurement_stamp(e.measurement);
        const NavigationMeasurementType existing_type =
          measurement_type(e.measurement);
        if (existing_stamp != stamp ||
            existing_type != measurement_type(observation))
        {
          ++diag_.identity_conflict;
          result.status = BufferAdmitStatus::IdentityConflict;
          return result;
        }
        ++diag_.duplicate;
        result.status = BufferAdmitStatus::Duplicate;
        return result;
      }
    }
    // Map stale — treat as duplicate.
    ++diag_.duplicate;
    result.status = BufferAdmitStatus::Duplicate;
    return result;
  }

  if (pending_.size() >= config_.max_pending) {
    ++diag_.overflow;
    result.status = BufferAdmitStatus::Overflow;
    return result;
  }

  // Admit.
  PendingEntry entry;
  entry.measurement = observation;
  entry.insert_seq = next_insert_seq_++;
  const auto insert_at = std::upper_bound(
    pending_.begin(), pending_.end(), entry, pending_less);
  pending_.insert(insert_at, std::move(entry));
  pending_by_identity_.emplace(id, 1);
  ++diag_.admitted;
  note_pending_peak();
  result.status = BufferAdmitStatus::Admitted;

  // Update latest after successful admit only.
  if (!has_latest_ || stamp > t_latest_) {
    t_latest_ = stamp;
    has_latest_ = true;
  }
  (void)try_update_watermark_from_latest();
  result.released = release_eligible();
  return result;
}

BufferAdvanceResult NavigationMeasurementBuffer::advance_watermark(Timestamp stamp)
{
  BufferAdvanceResult result;
  if (!timestamp_in_domain(stamp)) {
    return result;
  }
  if (has_watermark_ && stamp < t_watermark_) {
    // Backward: reject (no-op on watermark).
    return result;
  }
  if (!has_watermark_ || stamp > t_watermark_) {
    t_watermark_ = stamp;
    has_watermark_ = true;
    ++diag_.watermark_advances;
    result.accepted = true;
  } else {
    // Equal to current watermark: accepted no-op advance.
    result.accepted = true;
  }
  result.released = release_eligible();
  return result;
}

BufferAdvanceResult NavigationMeasurementBuffer::flush()
{
  BufferAdvanceResult result;
  ++diag_.flush_operations;
  result.accepted = true;

  Timestamp frontier = has_watermark_ ? t_watermark_ : 0;
  bool have = has_watermark_;
  if (has_latest_) {
    if (!have || t_latest_ > frontier) {
      frontier = t_latest_;
      have = true;
    }
  }
  if (have) {
    if (!has_watermark_ || frontier > t_watermark_) {
      t_watermark_ = frontier;
      has_watermark_ = true;
    }
  }
  result.released = release_eligible();
  return result;
}

}  // namespace nam
