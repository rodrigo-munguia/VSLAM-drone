#ifndef NAM_VISUAL_PENDING_FRAME_STORE_HPP
#define NAM_VISUAL_PENDING_FRAME_STORE_HPP

// Bounded pending-frame ownership for chronological camera-event release
// (NAM-A3.4b Gate P). Holds deep-owned grayscale frames keyed by sequence so
// delayed geometry-dependent processing can resolve the correct image.
// OpenCV stays in nam_visual — never place images in nam_core.

#include "camera_model.hpp"
#include "visual/camera_frame.hpp"

#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <unordered_map>

namespace nam
{
namespace visual
{

enum class PendingFrameStatus : std::uint8_t
{
  Ok = 0,
  Overflow = 1,
  Duplicate = 2,
  Invalid = 3,
  NotFound = 4,
  CalibrationMismatch = 5,
};

struct PendingFrameRecord
{
  CameraFrame frame;
  CameraModelConfig calibration;
  bool processed = false;
};

struct PendingFrameDiagnostics
{
  std::uint64_t admitted = 0;
  std::uint64_t taken = 0;
  std::uint64_t expired = 0;
  std::uint64_t overflow = 0;
  std::uint64_t duplicate = 0;
  std::uint64_t cleared_calibration = 0;
  std::size_t max_pending = 0;
  std::size_t current_pending = 0;
};

class PendingFrameStore
{
public:
  explicit PendingFrameStore(std::size_t max_pending = 64);

  void set_max_pending(std::size_t n);
  std::size_t max_pending() const { return max_pending_; }
  std::size_t size() const { return order_.size(); }

  PendingFrameStatus admit(
    const CameraFrame & frame, const CameraModelConfig & calibration);

  // Non-owning view; nullptr if missing.
  const PendingFrameRecord * find(std::uint64_t sequence) const;

  // Take ownership of a pending frame (removes from store).
  std::optional<PendingFrameRecord> take(std::uint64_t sequence);

  // Mark processed in-place without removing (for exactly-once bookkeeping).
  bool mark_processed(std::uint64_t sequence);

  bool was_processed(std::uint64_t sequence) const;

  // Drop frames with acquisition_stamp < frontier (expired for late release).
  std::size_t expire_before(Timestamp frontier);

  // Drop all frames with incompatible calibration generation.
  std::size_t clear_generation(std::uint64_t keep_generation);

  void clear();

  const PendingFrameDiagnostics & diagnostics() const { return diag_; }

private:
  std::size_t max_pending_{64};
  std::deque<std::uint64_t> order_;
  std::unordered_map<std::uint64_t, PendingFrameRecord> by_seq_;
  std::unordered_map<std::uint64_t, bool> processed_history_;
  PendingFrameDiagnostics diag_;

  void note_peak();
  void trim_processed_history();
};

}  // namespace visual
}  // namespace nam

#endif  // NAM_VISUAL_PENDING_FRAME_STORE_HPP
