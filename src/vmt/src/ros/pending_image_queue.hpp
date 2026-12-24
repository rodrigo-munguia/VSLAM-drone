#ifndef VMT_PENDING_IMAGE_QUEUE_HPP
#define VMT_PENDING_IMAGE_QUEUE_HPP

// Bounded pending-image queue for measurement-time sync (VMT-IMPL-A7a).
// Chronological acquisition-time order. No extrapolation. No callback blocking.

#include "camera_calibration.hpp"
#include "camera_pose_query.hpp"
#include "nav_types.hpp"
#include "vmt_processor.hpp"

#include <opencv2/core.hpp>

#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <optional>
#include <string>

namespace vmt
{

struct PendingImageQueueConfig
{
  std::size_t max_pending = 32;
  // Measurement-time wait: drop if newest nav stamp is past image_stamp by
  // more than this and CameraPoseQuery still fails (0 = disable timeout).
  Timestamp max_wait_ns = 200000000;  // 200 ms acquisition-time
};

enum class PendingDropReason
{
  None = 0,
  DuplicateStamp,
  Overflow,
  Timeout,
  MissingCalibration,
  IncompatibleCalibration,
  MissingExtrinsics,
  NavigationFailure,
  ClockReset,
  ProcessingStopped,
  ProcessRejected,
};

const char * to_string(PendingDropReason reason);

struct PendingImage
{
  Timestamp stamp = 0;
  cv::Mat image;
};

struct PendingProcessOutcome
{
  bool processed = false;
  PendingDropReason drop_reason = PendingDropReason::None;
  FrameProcessResult frame_result;
  std::string message;
};

struct PendingImageDiagnostics
{
  std::uint64_t enqueued = 0;
  std::uint64_t processed = 0;
  std::uint64_t dropped_duplicate = 0;
  std::uint64_t dropped_overflow = 0;
  std::uint64_t dropped_timeout = 0;
  std::uint64_t dropped_missing_calibration = 0;
  std::uint64_t dropped_incompatible_calibration = 0;
  std::uint64_t dropped_missing_extrinsics = 0;
  std::uint64_t dropped_navigation = 0;
  std::uint64_t dropped_clock_reset = 0;
  std::uint64_t dropped_processing_stopped = 0;
  std::uint64_t dropped_process_rejected = 0;
};

class PendingImageQueue
{
public:
  explicit PendingImageQueue(const PendingImageQueueConfig & config = {});

  void clear(PendingDropReason reason = PendingDropReason::ClockReset);
  std::size_t size() const { return queue_.size(); }
  const PendingImageDiagnostics & diagnostics() const { return diag_; }

  // Insert by acquisition stamp. Duplicate → reject. OOO → chronological insert.
  // Overflow drops the oldest pending entry.
  bool enqueue(Timestamp stamp, const cv::Mat & image, PendingDropReason * drop);

  // Attempt to process eligible head frames in chronological order.
  // `newest_nav_stamp` is max(newest position, newest attitude), or nullopt
  // when either buffer is empty.
  using ProcessFn = std::function<PendingProcessOutcome(
    const PendingImage & pending,
    const CameraPose & camera)>;

  void drain(
    const CameraPoseQuery & pose_query,
    bool extrinsics_valid,
    bool calibration_available,
    bool calibration_compatible,
    std::optional<Timestamp> newest_nav_stamp,
    const ProcessFn & process_fn);

private:
  void note_drop(PendingDropReason reason);

  PendingImageQueueConfig config_;
  std::deque<PendingImage> queue_;
  PendingImageDiagnostics diag_;
};

}  // namespace vmt

#endif  // VMT_PENDING_IMAGE_QUEUE_HPP
