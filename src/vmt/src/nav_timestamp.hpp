#ifndef VMT_NAV_TIMESTAMP_HPP
#define VMT_NAV_TIMESTAMP_HPP

// Acquisition timestamps for VMT navigation (VMT-IMPL-A4a).
// Signed 64-bit nanoseconds in a common clock domain (e.g. ROS header stamp).
// Absolute stamps must not be subtracted in floating point except via
// timestamp_delta_seconds. Zero is a valid timestamp.

#include <cmath>
#include <cstdint>
#include <limits>

namespace vmt
{

using Timestamp = std::int64_t;

constexpr Timestamp kTimestampMin = std::numeric_limits<Timestamp>::min() / 4;
constexpr Timestamp kTimestampMax = std::numeric_limits<Timestamp>::max() / 4;
constexpr double kMaxNavIntervalSeconds = 1.0e6;

inline bool timestamp_in_domain(Timestamp t)
{
  return t >= kTimestampMin && t <= kTimestampMax;
}

// dt = (newer - older) * 1e-9. Requires newer >= older.
inline bool timestamp_delta_seconds(
  Timestamp newer, Timestamp older, double & dt_out)
{
  if (!timestamp_in_domain(newer) || !timestamp_in_domain(older)) {
    return false;
  }
  if (newer < older) {
    return false;
  }
  const Timestamp diff = newer - older;
  const double dt = static_cast<double>(diff) * 1.0e-9;
  if (!(dt >= 0.0) || !std::isfinite(dt) || dt > kMaxNavIntervalSeconds) {
    return false;
  }
  dt_out = dt;
  return true;
}

inline Timestamp seconds_to_timestamp(double seconds)
{
  if (!std::isfinite(seconds)) {
    return 0;
  }
  const double ns = seconds * 1.0e9;
  if (ns > static_cast<double>(kTimestampMax)) {
    return kTimestampMax;
  }
  if (ns < static_cast<double>(kTimestampMin)) {
    return kTimestampMin;
  }
  return static_cast<Timestamp>(std::llround(ns));
}

}  // namespace vmt

#endif  // VMT_NAV_TIMESTAMP_HPP
