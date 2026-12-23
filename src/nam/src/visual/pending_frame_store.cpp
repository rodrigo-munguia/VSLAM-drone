#include "visual/pending_frame_store.hpp"

#include "timestamp.hpp"

#include <algorithm>
#include <utility>

namespace nam
{
namespace visual
{

PendingFrameStore::PendingFrameStore(std::size_t max_pending)
: max_pending_(max_pending == 0 ? 1 : max_pending)
{
}

void PendingFrameStore::set_max_pending(std::size_t n)
{
  max_pending_ = n == 0 ? 1 : n;
}

void PendingFrameStore::note_peak()
{
  diag_.current_pending = order_.size();
  diag_.max_pending = std::max(diag_.max_pending, order_.size());
}

void PendingFrameStore::trim_processed_history()
{
  // Bound processed-history to 2× max_pending (exactly-once over reorder window).
  const std::size_t cap = max_pending_ * 2;
  while (processed_history_.size() > cap) {
    processed_history_.erase(processed_history_.begin());
  }
}

PendingFrameStatus PendingFrameStore::admit(
  const CameraFrame & frame, const CameraModelConfig & calibration)
{
  if (frame.gray.empty() || frame.sequence == 0 ||
      !timestamp_in_domain(frame.acquisition_stamp))
  {
    return PendingFrameStatus::Invalid;
  }
  if (by_seq_.count(frame.sequence) != 0) {
    ++diag_.duplicate;
    return PendingFrameStatus::Duplicate;
  }
  if (order_.size() >= max_pending_) {
    ++diag_.overflow;
    return PendingFrameStatus::Overflow;
  }

  PendingFrameRecord rec;
  rec.frame = frame;
  rec.frame.gray = frame.gray.clone();
  rec.calibration = calibration;
  rec.processed = false;
  by_seq_.emplace(frame.sequence, std::move(rec));
  order_.push_back(frame.sequence);
  ++diag_.admitted;
  note_peak();
  return PendingFrameStatus::Ok;
}

const PendingFrameRecord * PendingFrameStore::find(std::uint64_t sequence) const
{
  const auto it = by_seq_.find(sequence);
  if (it == by_seq_.end()) {
    return nullptr;
  }
  return &it->second;
}

std::optional<PendingFrameRecord> PendingFrameStore::take(std::uint64_t sequence)
{
  auto it = by_seq_.find(sequence);
  if (it == by_seq_.end()) {
    return std::nullopt;
  }
  PendingFrameRecord out = std::move(it->second);
  by_seq_.erase(it);
  for (auto o = order_.begin(); o != order_.end(); ++o) {
    if (*o == sequence) {
      order_.erase(o);
      break;
    }
  }
  ++diag_.taken;
  note_peak();
  return out;
}

bool PendingFrameStore::mark_processed(std::uint64_t sequence)
{
  auto it = by_seq_.find(sequence);
  if (it != by_seq_.end()) {
    it->second.processed = true;
  }
  processed_history_[sequence] = true;
  trim_processed_history();
  return true;
}

bool PendingFrameStore::was_processed(std::uint64_t sequence) const
{
  const auto it = by_seq_.find(sequence);
  if (it != by_seq_.end() && it->second.processed) {
    return true;
  }
  const auto h = processed_history_.find(sequence);
  return h != processed_history_.end() && h->second;
}

std::size_t PendingFrameStore::expire_before(Timestamp frontier)
{
  std::size_t n = 0;
  auto o = order_.begin();
  while (o != order_.end()) {
    auto it = by_seq_.find(*o);
    if (it == by_seq_.end()) {
      o = order_.erase(o);
      continue;
    }
    if (it->second.frame.acquisition_stamp < frontier) {
      by_seq_.erase(it);
      o = order_.erase(o);
      ++n;
      ++diag_.expired;
    } else {
      ++o;
    }
  }
  note_peak();
  return n;
}

std::size_t PendingFrameStore::clear_generation(std::uint64_t keep_generation)
{
  std::size_t n = 0;
  auto o = order_.begin();
  while (o != order_.end()) {
    auto it = by_seq_.find(*o);
    if (it == by_seq_.end()) {
      o = order_.erase(o);
      continue;
    }
    if (it->second.frame.calibration_generation != keep_generation) {
      by_seq_.erase(it);
      o = order_.erase(o);
      ++n;
      ++diag_.cleared_calibration;
    } else {
      ++o;
    }
  }
  note_peak();
  return n;
}

void PendingFrameStore::clear()
{
  order_.clear();
  by_seq_.clear();
  note_peak();
}

}  // namespace visual
}  // namespace nam
