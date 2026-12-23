#ifndef NAM_TIMESTAMP_HPP
#define NAM_TIMESTAMP_HPP

// ROS-independent acquisition timestamps (NAM-A2a.6b1).
// Signed 64-bit nanoseconds in a common time domain (e.g. ROS stamp as ns).
// Not wall-clock, not callback arrival time. Zero is a valid timestamp —
// initialization status is tracked separately.
//
// Elapsed intervals convert to double seconds only for NavigationFilter::predict.
// Absolute timestamps must not be subtracted in floating point.

#include <cmath>
#include <cstdint>
#include <limits>

namespace nam
{

using Timestamp = std::int64_t;

constexpr Timestamp kTimestampMin = std::numeric_limits<Timestamp>::min() / 4;
constexpr Timestamp kTimestampMax = std::numeric_limits<Timestamp>::max() / 4;

// Maximum supported positive prediction interval (~1e6 s).
constexpr double kMaxPredictIntervalSeconds = 1.0e6;

inline bool timestamp_in_domain(Timestamp t)
{
  return t >= kTimestampMin && t <= kTimestampMax;
}

// dt = (newer - older) * 1e-9. Requires newer >= older. Rejects overflow /
// excessive intervals. On failure, dt_out unchanged.
inline bool timestamp_delta_seconds(
  Timestamp newer, Timestamp older, double & dt_out)
{
  if (!timestamp_in_domain(newer) || !timestamp_in_domain(older)) {
    return false;
  }
  if (newer < older) {
    return false;
  }
  // Safe: both in reduced domain so difference fits in int64.
  const Timestamp diff = newer - older;
  const double dt = static_cast<double>(diff) * 1.0e-9;
  if (!(dt >= 0.0) || !std::isfinite(dt) || dt > kMaxPredictIntervalSeconds) {
    return false;
  }
  dt_out = dt;
  return true;
}

inline Timestamp seconds_to_timestamp_delta(double seconds)
{
  if (!std::isfinite(seconds) || seconds < 0.0) {
    return 0;
  }
  const double ns = seconds * 1.0e9;
  if (ns > static_cast<double>(std::numeric_limits<Timestamp>::max())) {
    return std::numeric_limits<Timestamp>::max();
  }
  return static_cast<Timestamp>(ns + 0.5);
}

}  // namespace nam

#endif  // NAM_TIMESTAMP_HPP
