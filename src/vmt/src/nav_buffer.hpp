#ifndef VMT_NAV_BUFFER_HPP
#define VMT_NAV_BUFFER_HPP

// Bounded chronological buffers for position and attitude (VMT-IMPL-A4a).
//
// Policies:
//   - Samples stored sorted by stamp ascending.
//   - Duplicate stamp: replace existing sample (last write wins).
//   - Out-of-order: insert at correct chronological index.
//   - Overflow: drop oldest sample(s).
//   - Invalid sample (nonfinite / bad quat / bad stamp): reject insert.
//   - Query: exact match or interpolate between bracketing samples only
//     (no extrapolation). Optional max_interval_ns rejects large gaps.

#include "nav_types.hpp"
#include "quat_math.hpp"

#include <cstddef>
#include <deque>
#include <string>

namespace vmt
{

struct NavBufferConfig
{
  std::size_t max_samples = 256;
  // If > 0, interpolation fails when (t1 - t0) exceeds this many nanoseconds.
  Timestamp max_interval_ns = 0;  // 0 = disabled
};

enum class NavInsertStatus
{
  Ok = 0,
  RejectedInvalid,
  RejectedCapacity,  // unused with drop-oldest policy; kept for diagnostics
};

class PositionBuffer
{
public:
  explicit PositionBuffer(const NavBufferConfig & config = {});

  const NavBufferConfig & config() const { return config_; }
  std::size_t size() const { return samples_.size(); }
  void clear() { samples_.clear(); }

  NavInsertStatus insert(const TimestampedPosition & sample);

  // Exact or linear interpolation. No extrapolation.
  NavQueryStatus query(Timestamp stamp, TimestampedPosition & out) const;

  bool empty() const { return samples_.empty(); }
  Timestamp oldest_stamp() const;
  Timestamp newest_stamp() const;

private:
  NavBufferConfig config_;
  std::deque<TimestampedPosition> samples_;
};

class AttitudeBuffer
{
public:
  explicit AttitudeBuffer(const NavBufferConfig & config = {});

  const NavBufferConfig & config() const { return config_; }
  std::size_t size() const { return samples_.size(); }
  void clear() { samples_.clear(); }

  NavInsertStatus insert(const TimestampedAttitude & sample);

  // Exact or SLERP. No extrapolation. Shortest-path sign handling.
  NavQueryStatus query(Timestamp stamp, TimestampedAttitude & out) const;

  bool empty() const { return samples_.empty(); }
  Timestamp oldest_stamp() const;
  Timestamp newest_stamp() const;

private:
  NavBufferConfig config_;
  std::deque<TimestampedAttitude> samples_;
};

// Combined vehicle pose at a stamp (independent brackets for p and q).
class NavigationStateProvider
{
public:
  explicit NavigationStateProvider(const NavBufferConfig & config = {});

  PositionBuffer & positions() { return positions_; }
  AttitudeBuffer & attitudes() { return attitudes_; }
  const PositionBuffer & positions() const { return positions_; }
  const AttitudeBuffer & attitudes() const { return attitudes_; }

  NavInsertStatus insert_position(const TimestampedPosition & sample);
  NavInsertStatus insert_attitude(const TimestampedAttitude & sample);

  // Requires both position and attitude available at stamp.
  NavQueryStatus query_vehicle_pose(Timestamp stamp, VehiclePose & out) const;

private:
  PositionBuffer positions_;
  AttitudeBuffer attitudes_;
};

}  // namespace vmt

#endif  // VMT_NAV_BUFFER_HPP
