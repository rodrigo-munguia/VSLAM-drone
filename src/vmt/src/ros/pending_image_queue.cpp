#include "ros/pending_image_queue.hpp"

#include <algorithm>

namespace vmt
{

const char * to_string(PendingDropReason reason)
{
  switch (reason) {
    case PendingDropReason::None: return "none";
    case PendingDropReason::DuplicateStamp: return "duplicate_stamp";
    case PendingDropReason::Overflow: return "overflow";
    case PendingDropReason::Timeout: return "timeout";
    case PendingDropReason::MissingCalibration: return "missing_calibration";
    case PendingDropReason::IncompatibleCalibration:
      return "incompatible_calibration";
    case PendingDropReason::MissingExtrinsics: return "missing_extrinsics";
    case PendingDropReason::NavigationFailure: return "navigation_failure";
    case PendingDropReason::ClockReset: return "clock_reset";
    case PendingDropReason::ProcessingStopped: return "processing_stopped";
    case PendingDropReason::ProcessRejected: return "process_rejected";
  }
  return "unknown";
}

PendingImageQueue::PendingImageQueue(const PendingImageQueueConfig & config)
: config_(config)
{
}

void PendingImageQueue::note_drop(PendingDropReason reason)
{
  switch (reason) {
    case PendingDropReason::DuplicateStamp: ++diag_.dropped_duplicate; break;
    case PendingDropReason::Overflow: ++diag_.dropped_overflow; break;
    case PendingDropReason::Timeout: ++diag_.dropped_timeout; break;
    case PendingDropReason::MissingCalibration:
      ++diag_.dropped_missing_calibration; break;
    case PendingDropReason::IncompatibleCalibration:
      ++diag_.dropped_incompatible_calibration; break;
    case PendingDropReason::MissingExtrinsics:
      ++diag_.dropped_missing_extrinsics; break;
    case PendingDropReason::NavigationFailure:
      ++diag_.dropped_navigation; break;
    case PendingDropReason::ClockReset: ++diag_.dropped_clock_reset; break;
    case PendingDropReason::ProcessingStopped:
      ++diag_.dropped_processing_stopped; break;
    case PendingDropReason::ProcessRejected:
      ++diag_.dropped_process_rejected; break;
    case PendingDropReason::None: break;
  }
}

void PendingImageQueue::clear(PendingDropReason reason)
{
  while (!queue_.empty()) {
    note_drop(reason);
    queue_.pop_front();
  }
}

bool PendingImageQueue::enqueue(
  Timestamp stamp, const cv::Mat & image, PendingDropReason * drop)
{
  auto set_drop = [&](PendingDropReason r) {
    if (drop != nullptr) {
      *drop = r;
    }
  };
  if (!timestamp_in_domain(stamp) || image.empty()) {
    set_drop(PendingDropReason::ProcessRejected);
    note_drop(PendingDropReason::ProcessRejected);
    return false;
  }
  for (const auto & e : queue_) {
    if (e.stamp == stamp) {
      set_drop(PendingDropReason::DuplicateStamp);
      note_drop(PendingDropReason::DuplicateStamp);
      return false;
    }
  }

  PendingImage entry;
  entry.stamp = stamp;
  entry.image = image.clone();

  auto it = std::lower_bound(
    queue_.begin(), queue_.end(), stamp,
    [](const PendingImage & e, Timestamp s) { return e.stamp < s; });
  queue_.insert(it, std::move(entry));
  ++diag_.enqueued;

  while (queue_.size() > config_.max_pending) {
    note_drop(PendingDropReason::Overflow);
    queue_.pop_front();
  }
  set_drop(PendingDropReason::None);
  return true;
}

void PendingImageQueue::drain(
  const CameraPoseQuery & pose_query,
  bool extrinsics_valid,
  bool calibration_available,
  bool calibration_compatible,
  std::optional<Timestamp> newest_nav_stamp,
  const ProcessFn & process_fn)
{
  while (!queue_.empty()) {
    const PendingImage & head = queue_.front();

    if (!calibration_available) {
      // Keep waiting — do not drop for missing calibration until timeout.
      if (newest_nav_stamp.has_value() && config_.max_wait_ns > 0 &&
        *newest_nav_stamp > head.stamp &&
        (*newest_nav_stamp - head.stamp) > config_.max_wait_ns)
      {
        note_drop(PendingDropReason::MissingCalibration);
        queue_.pop_front();
        continue;
      }
      break;
    }
    if (!calibration_compatible) {
      note_drop(PendingDropReason::IncompatibleCalibration);
      queue_.pop_front();
      continue;
    }
    if (!extrinsics_valid) {
      if (newest_nav_stamp.has_value() && config_.max_wait_ns > 0 &&
        *newest_nav_stamp > head.stamp &&
        (*newest_nav_stamp - head.stamp) > config_.max_wait_ns)
      {
        note_drop(PendingDropReason::MissingExtrinsics);
        queue_.pop_front();
        continue;
      }
      break;
    }

    CameraPose camera;
    const NavQueryStatus nav_st = pose_query.query(head.stamp, camera);
    if (nav_st != NavQueryStatus::Ok) {
      const bool timed_out =
        newest_nav_stamp.has_value() && config_.max_wait_ns > 0 &&
        *newest_nav_stamp > head.stamp &&
        (*newest_nav_stamp - head.stamp) > config_.max_wait_ns;
      if (timed_out) {
        note_drop(
          (nav_st == NavQueryStatus::InvalidExtrinsics) ?
          PendingDropReason::MissingExtrinsics :
          PendingDropReason::Timeout);
        queue_.pop_front();
        continue;
      }
      // Still waiting for navigation brackets — stop so later frames wait too.
      // Newer frames must not process ahead of an older still-eligible frame.
      break;
    }

    PendingProcessOutcome outcome = process_fn(head, camera);
    if (outcome.processed) {
      ++diag_.processed;
      queue_.pop_front();
      continue;
    }
    note_drop(
      outcome.drop_reason == PendingDropReason::None ?
      PendingDropReason::ProcessRejected : outcome.drop_reason);
    queue_.pop_front();
  }
}

}  // namespace vmt
