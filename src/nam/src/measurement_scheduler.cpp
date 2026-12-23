#include "measurement_scheduler.hpp"

#include <cmath>
#include <limits>

namespace nam
{

bool MeasurementScheduler::configure(double frequency_hz)
{
  if (!std::isfinite(frequency_hz) || frequency_hz < 0.0) {
    return false;
  }

  // Explicit unlimited mode (0 Hz). No period; no division by zero.
  if (frequency_hz == 0.0) {
    frequency_hz_ = 0.0;
    period_ns_ = 0;
    unlimited_ = true;
    configured_ = true;
    return true;
  }

  const double period_s = 1.0 / frequency_hz;
  const double period_ns_d = period_s * 1.0e9;
  if (!(period_ns_d >= 1.0) ||
      period_ns_d > static_cast<double>(std::numeric_limits<Timestamp>::max() / 4)) {
    return false;
  }
  // Nearest-ns period. Non-integer periods keep phase via integer steps from
  // the anchor (small quantization vs continuous T).
  const Timestamp period = static_cast<Timestamp>(std::llround(period_ns_d));
  if (period <= 0) {
    return false;
  }
  frequency_hz_ = frequency_hz;
  period_ns_ = period;
  unlimited_ = false;
  configured_ = true;
  return true;
}

void MeasurementScheduler::reset(
  Timestamp init_epoch, bool first_ordinary_after_init)
{
  anchor_ = init_epoch;
  if (!configured_) {
    next_eligible_ = init_epoch;
    return;
  }
  if (unlimited_) {
    next_eligible_ = init_epoch;
    return;
  }
  if (first_ordinary_after_init) {
    next_eligible_ = init_epoch + period_ns_;
  } else {
    next_eligible_ = init_epoch;
  }
}

bool MeasurementScheduler::is_eligible(Timestamp stamp) const
{
  if (!configured_) {
    return false;
  }
  if (unlimited_) {
    return true;
  }
  return stamp >= next_eligible_;
}

bool MeasurementScheduler::select(Timestamp stamp)
{
  if (!is_eligible(stamp)) {
    return false;
  }
  if (unlimited_) {
    return true;
  }
  // Advance by whole periods until strictly after selected sample.
  //   n = floor((stamp - anchor) / period) + 1
  //   next = anchor + n * period
  if (stamp >= anchor_) {
    const Timestamp elapsed = stamp - anchor_;
    const Timestamp n = elapsed / period_ns_ + 1;
    if (n > 0 &&
        period_ns_ > (std::numeric_limits<Timestamp>::max() - anchor_) / n)
    {
      next_eligible_ = stamp;
      while (next_eligible_ <= stamp) {
        if (next_eligible_ > std::numeric_limits<Timestamp>::max() - period_ns_) {
          break;
        }
        next_eligible_ += period_ns_;
      }
    } else {
      next_eligible_ = anchor_ + n * period_ns_;
      if (next_eligible_ <= stamp) {
        next_eligible_ += period_ns_;
      }
    }
  } else {
    while (next_eligible_ <= stamp) {
      next_eligible_ += period_ns_;
    }
  }
  return true;
}

Timestamp MeasurementScheduler::naive_next_after(
  Timestamp selected, Timestamp period_ns)
{
  return selected + period_ns;
}

}  // namespace nam
