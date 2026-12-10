#ifndef LOCALSLAM_EXTERNAL_XY_HISTORY_BUFFER_HPP_
#define LOCALSLAM_EXTERNAL_XY_HISTORY_BUFFER_HPP_

/**
 * A3 — Pre-enable external horizontal position history (Mode 2).
 * Independent of PendingLatestSlots / EKF ingress; pattern matches
 * AttitudeHistoryBuffer (A2).
 */

#include <cmath>
#include <cstdint>
#include <deque>
#include <mutex>
#include <vector>

namespace localslam
{

struct ExternalXyHistorySample
{
  int64_t time_ns{0};
  double x_n{0.0};  // normalized external nav X
  double y_n{0.0};  // normalized external nav Y
};

struct ExternalXyHistoryBufferConfig
{
  double retention_s{3.0};
  std::size_t capacity{128};
};

class ExternalXyHistoryBuffer
{
public:
  explicit ExternalXyHistoryBuffer(ExternalXyHistoryBufferConfig cfg = {})
  : cfg_(cfg)
  {
  }

  void set_config(const ExternalXyHistoryBufferConfig & cfg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    cfg_ = cfg;
    trim_unlocked();
  }

  void clear()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    samples_.clear();
  }

  /** Insert sample; drops non-finite; replaces exact duplicate time_ns. */
  void push(const ExternalXyHistorySample & s)
  {
    if (!std::isfinite(s.x_n) || !std::isfinite(s.y_n) || s.time_ns <= 0) {
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    for (auto it = samples_.rbegin(); it != samples_.rend(); ++it) {
      if (it->time_ns == s.time_ns) {
        *it = s;
        return;
      }
      if (it->time_ns < s.time_ns) {
        break;
      }
    }
    auto it = samples_.begin();
    while (it != samples_.end() && it->time_ns < s.time_ns) {
      ++it;
    }
    samples_.insert(it, s);
    trim_unlocked();
  }

  std::vector<ExternalXyHistorySample> snapshot() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return std::vector<ExternalXyHistorySample>(samples_.begin(), samples_.end());
  }

  std::size_t size() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return samples_.size();
  }

private:
  void trim_unlocked()
  {
    while (samples_.size() > cfg_.capacity) {
      samples_.pop_front();
    }
    if (samples_.empty() || !(cfg_.retention_s > 0.0)) {
      return;
    }
    const int64_t newest = samples_.back().time_ns;
    const int64_t retain_ns =
      static_cast<int64_t>(cfg_.retention_s * 1e9);
    const int64_t cutoff = newest - retain_ns;
    while (!samples_.empty() && samples_.front().time_ns < cutoff) {
      samples_.pop_front();
    }
  }

  ExternalXyHistoryBufferConfig cfg_{};
  mutable std::mutex mutex_;
  std::deque<ExternalXyHistorySample> samples_;
};

}  // namespace localslam

#endif  // LOCALSLAM_EXTERNAL_XY_HISTORY_BUFFER_HPP_
