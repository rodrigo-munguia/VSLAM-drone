#pragma once
// LSLAM-TIME-B1: lightweight acquisition / state timestamp (int64 nanoseconds).
//
// Units: signed nanoseconds since an epoch established at the *input boundary*
// (typically ROS Time / bag / dataset stamps already expressed in one domain).
// This module does not synchronize sensor clocks.
//
// Validity is independent of the numeric value: timestamp zero may be valid.
// Floating-point storage of absolute epochs is avoided.

#include <cmath>
#include <cstdint>
#include <limits>

#include "builtin_interfaces/msg/time.hpp"

// Global scope: matches DATA / modality structs in localslam_types.hpp.
struct TimestampNs
{
  int64_t ns{0};
  bool valid{false};

  static TimestampNs Invalid()
  {
    return TimestampNs{};
  }

  /** ROS header stamp — always marked valid (including (0,0)). */
  static TimestampNs FromRos(const builtin_interfaces::msg::Time & stamp)
  {
    TimestampNs t;
    t.ns = static_cast<int64_t>(stamp.sec) * 1000000000LL +
           static_cast<int64_t>(stamp.nanosec);
    t.valid = true;
    return t;
  }

  /**
   * Legacy millisecond field. Always marked valid when called from a message
   * that carries an explicit ms time (including zero).
   * Sub-millisecond information is not recoverable from ms-only sources.
   */
  static TimestampNs FromMs(long int ms)
  {
    TimestampNs t;
    t.ns = static_cast<int64_t>(ms) * 1000000LL;
    t.valid = true;
    return t;
  }

  /** Truncate toward −∞ of ns→ms (matches historical stamp_to_ms for ≥0). */
  long int to_ms() const
  {
    if (!valid) {
      return 0;
    }
    return static_cast<long int>(ns / 1000000LL);
  }

  builtin_interfaces::msg::Time to_ros() const
  {
    builtin_interfaces::msg::Time stamp;
    if (!valid) {
      return stamp;
    }
    stamp.sec = static_cast<int32_t>(ns / 1000000000LL);
    stamp.nanosec = static_cast<uint32_t>(ns % 1000000000LL);
    if (ns < 0 && (ns % 1000000000LL) != 0) {
      // Negative with remainder: normalize nanosec into [0, 1e9).
      stamp.sec -= 1;
      stamp.nanosec = static_cast<uint32_t>(1000000000LL + (ns % 1000000000LL));
    }
    return stamp;
  }
};

/** Seconds of (a − b). NaN if either invalid. */
inline double timestamp_delta_seconds(const TimestampNs & a, const TimestampNs & b)
{
  if (!a.valid || !b.valid) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  return static_cast<double>(a.ns - b.ns) * 1e-9;
}

inline long int stamp_to_ms_ros(const builtin_interfaces::msg::Time & stamp)
{
  return TimestampNs::FromRos(stamp).to_ms();
}

namespace localslam
{
// Prefer unqualified TimestampNs via ADL / include; alias for namespaced code.
using ::TimestampNs;
using ::timestamp_delta_seconds;

/**
 * Delayed estimation horizon for UAV noise_driven cycles.
 * t_logical: ROS clock (RCL_ROS_TIME). t_horizon = t_logical − Estimation_delay_s.
 * Authoritative filter state time t_state generally lags t_logical when delay > 0.
 * Invalid or negative delay is treated as zero (caller may log from parameters load).
 */
inline TimestampNs estimation_horizon(
  const TimestampNs & logical_time, double estimation_delay_s)
{
  if (!logical_time.valid) {
    return TimestampNs::Invalid();
  }
  if (!std::isfinite(estimation_delay_s) || estimation_delay_s < 0.0) {
    estimation_delay_s = 0.0;
  }
  const int64_t delay_ns =
    static_cast<int64_t>(std::llround(estimation_delay_s * 1e9));
  TimestampNs h;
  h.ns = logical_time.ns - delay_ns;
  h.valid = true;
  return h;
}
}  // namespace localslam
