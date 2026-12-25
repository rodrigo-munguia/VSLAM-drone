#ifndef LOCALSLAM_ATTITUDE_HISTORY_BUFFER_HPP_
#define LOCALSLAM_ATTITUDE_HISTORY_BUFFER_HPP_

/**
 * A2 — Pre-enable complete attitude history (independent of PendingLatestSlots).
 */

#include <cmath>
#include <cstdint>
#include <deque>
#include <mutex>
#include <vector>

namespace localslam
{

struct AttitudeHistorySample
{
  int64_t time_ns{0};
  double roll{0.0};
  double pitch{0.0};
  double yaw{0.0};  // internal convention
  /** Optional nav→body WXYZ (A7b quaternion historical init). */
  double qw{1.0};
  double qx{0.0};
  double qy{0.0};
  double qz{0.0};
  bool has_quat{false};
};

struct AttitudeHistoryBufferConfig
{
  double retention_s{3.0};
  std::size_t capacity{512};
};

class AttitudeHistoryBuffer
{
public:
  explicit AttitudeHistoryBuffer(AttitudeHistoryBufferConfig cfg = {})
  : cfg_(cfg)
  {
  }

  void set_config(const AttitudeHistoryBufferConfig & cfg)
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

  /** Insert sample; drops non-finite RPY; replaces exact duplicate time_ns. */
  void push(const AttitudeHistorySample & s)
  {
    if (!std::isfinite(s.roll) || !std::isfinite(s.pitch) || !std::isfinite(s.yaw) ||
        s.time_ns <= 0)
    {
      return;
    }
    if (s.has_quat &&
        (!std::isfinite(s.qw) || !std::isfinite(s.qx) || !std::isfinite(s.qy) ||
         !std::isfinite(s.qz)))
    {
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    // Replace duplicate timestamp (last writer wins).
    for (auto it = samples_.rbegin(); it != samples_.rend(); ++it) {
      if (it->time_ns == s.time_ns) {
        *it = s;
        return;
      }
      if (it->time_ns < s.time_ns) {
        break;
      }
    }
    // Insert keeping ascending time order (tolerate mild OOO).
    auto it = samples_.begin();
    while (it != samples_.end() && it->time_ns < s.time_ns) {
      ++it;
    }
    samples_.insert(it, s);
    trim_unlocked();
  }

  std::vector<AttitudeHistorySample> snapshot() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return std::vector<AttitudeHistorySample>(samples_.begin(), samples_.end());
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

  AttitudeHistoryBufferConfig cfg_{};
  mutable std::mutex mutex_;
  std::deque<AttitudeHistorySample> samples_;
};

}  // namespace localslam

#endif  // LOCALSLAM_ATTITUDE_HISTORY_BUFFER_HPP_