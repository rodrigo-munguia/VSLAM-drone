#include "nav_buffer.hpp"

#include <algorithm>
#include <cmath>

namespace vmt
{
namespace
{

bool position_valid(const TimestampedPosition & s)
{
  if (!timestamp_in_domain(s.stamp)) {
    return false;
  }
  return std::isfinite(s.p_M[0]) && std::isfinite(s.p_M[1]) &&
    std::isfinite(s.p_M[2]);
}

bool attitude_valid(const TimestampedAttitude & s)
{
  if (!timestamp_in_domain(s.stamp)) {
    return false;
  }
  Quatd u;
  return quat_normalize(s.q_MB, u);
}

template<typename Sample>
typename std::deque<Sample>::iterator find_stamp(
  std::deque<Sample> & samples, Timestamp stamp)
{
  return std::lower_bound(
    samples.begin(), samples.end(), stamp,
    [](const Sample & s, Timestamp t) { return s.stamp < t; });
}

template<typename Sample>
void insert_sorted_replace(
  std::deque<Sample> & samples, const Sample & sample, std::size_t max_n)
{
  auto it = find_stamp(samples, sample.stamp);
  if (it != samples.end() && it->stamp == sample.stamp) {
    *it = sample;
  } else {
    samples.insert(it, sample);
  }
  while (samples.size() > max_n) {
    samples.pop_front();
  }
}

bool interval_ok(
  Timestamp t0, Timestamp t1, Timestamp max_interval_ns)
{
  if (max_interval_ns <= 0) {
    return true;
  }
  if (t1 < t0) {
    return false;
  }
  return (t1 - t0) <= max_interval_ns;
}

}  // namespace

PositionBuffer::PositionBuffer(const NavBufferConfig & config)
: config_(config)
{
  if (config_.max_samples == 0) {
    config_.max_samples = 1;
  }
}

NavInsertStatus PositionBuffer::insert(const TimestampedPosition & sample)
{
  if (!position_valid(sample)) {
    return NavInsertStatus::RejectedInvalid;
  }
  insert_sorted_replace(samples_, sample, config_.max_samples);
  return NavInsertStatus::Ok;
}

NavQueryStatus PositionBuffer::query(
  Timestamp stamp, TimestampedPosition & out) const
{
  if (!timestamp_in_domain(stamp)) {
    return NavQueryStatus::InvalidTimestamp;
  }
  if (samples_.empty()) {
    return NavQueryStatus::EmptyBuffer;
  }

  auto it = std::lower_bound(
    samples_.begin(), samples_.end(), stamp,
    [](const TimestampedPosition & s, Timestamp t) { return s.stamp < t; });

  if (it != samples_.end() && it->stamp == stamp) {
    out = *it;
    return NavQueryStatus::Ok;
  }
  if (it == samples_.begin() || it == samples_.end()) {
    return NavQueryStatus::NoBracket;
  }

  const TimestampedPosition & b = *it;
  const TimestampedPosition & a = *(it - 1);
  if (!interval_ok(a.stamp, b.stamp, config_.max_interval_ns)) {
    return NavQueryStatus::IntervalTooLarge;
  }

  double dt_ab = 0.0;
  double dt_aq = 0.0;
  if (!timestamp_delta_seconds(b.stamp, a.stamp, dt_ab) ||
    !timestamp_delta_seconds(stamp, a.stamp, dt_aq) || !(dt_ab > 0.0))
  {
    return NavQueryStatus::InvalidSample;
  }
  const double alpha = dt_aq / dt_ab;
  out.stamp = stamp;
  out.p_M = Vec3d(
    a.p_M[0] + alpha * (b.p_M[0] - a.p_M[0]),
    a.p_M[1] + alpha * (b.p_M[1] - a.p_M[1]),
    a.p_M[2] + alpha * (b.p_M[2] - a.p_M[2]));
  return NavQueryStatus::Ok;
}

Timestamp PositionBuffer::oldest_stamp() const
{
  return samples_.empty() ? 0 : samples_.front().stamp;
}

Timestamp PositionBuffer::newest_stamp() const
{
  return samples_.empty() ? 0 : samples_.back().stamp;
}

AttitudeBuffer::AttitudeBuffer(const NavBufferConfig & config)
: config_(config)
{
  if (config_.max_samples == 0) {
    config_.max_samples = 1;
  }
}

NavInsertStatus AttitudeBuffer::insert(const TimestampedAttitude & sample)
{
  if (!attitude_valid(sample)) {
    return NavInsertStatus::RejectedInvalid;
  }
  TimestampedAttitude stored = sample;
  Quatd u;
  if (!quat_normalize(sample.q_MB, u)) {
    return NavInsertStatus::RejectedInvalid;
  }
  stored.q_MB = u;
  insert_sorted_replace(samples_, stored, config_.max_samples);
  return NavInsertStatus::Ok;
}

NavQueryStatus AttitudeBuffer::query(
  Timestamp stamp, TimestampedAttitude & out) const
{
  if (!timestamp_in_domain(stamp)) {
    return NavQueryStatus::InvalidTimestamp;
  }
  if (samples_.empty()) {
    return NavQueryStatus::EmptyBuffer;
  }

  auto it = std::lower_bound(
    samples_.begin(), samples_.end(), stamp,
    [](const TimestampedAttitude & s, Timestamp t) { return s.stamp < t; });

  if (it != samples_.end() && it->stamp == stamp) {
    out = *it;
    return NavQueryStatus::Ok;
  }
  if (it == samples_.begin() || it == samples_.end()) {
    return NavQueryStatus::NoBracket;
  }

  const TimestampedAttitude & b = *it;
  const TimestampedAttitude & a = *(it - 1);
  if (!interval_ok(a.stamp, b.stamp, config_.max_interval_ns)) {
    return NavQueryStatus::IntervalTooLarge;
  }

  double dt_ab = 0.0;
  double dt_aq = 0.0;
  if (!timestamp_delta_seconds(b.stamp, a.stamp, dt_ab) ||
    !timestamp_delta_seconds(stamp, a.stamp, dt_aq) || !(dt_ab > 0.0))
  {
    return NavQueryStatus::InvalidSample;
  }
  const double alpha = dt_aq / dt_ab;
  Quatd q;
  if (!quat_slerp(a.q_MB, b.q_MB, alpha, q)) {
    return NavQueryStatus::InvalidSample;
  }
  out.stamp = stamp;
  out.q_MB = q;
  return NavQueryStatus::Ok;
}

Timestamp AttitudeBuffer::oldest_stamp() const
{
  return samples_.empty() ? 0 : samples_.front().stamp;
}

Timestamp AttitudeBuffer::newest_stamp() const
{
  return samples_.empty() ? 0 : samples_.back().stamp;
}

NavigationStateProvider::NavigationStateProvider(const NavBufferConfig & config)
: positions_(config)
, attitudes_(config)
{
}

NavInsertStatus NavigationStateProvider::insert_position(
  const TimestampedPosition & sample)
{
  return positions_.insert(sample);
}

NavInsertStatus NavigationStateProvider::insert_attitude(
  const TimestampedAttitude & sample)
{
  return attitudes_.insert(sample);
}

NavQueryStatus NavigationStateProvider::query_vehicle_pose(
  Timestamp stamp, VehiclePose & out) const
{
  TimestampedPosition p;
  TimestampedAttitude a;
  const NavQueryStatus sp = positions_.query(stamp, p);
  if (sp != NavQueryStatus::Ok) {
    if (sp == NavQueryStatus::EmptyBuffer || sp == NavQueryStatus::NoBracket ||
      sp == NavQueryStatus::IntervalTooLarge)
    {
      return NavQueryStatus::MissingPosition;
    }
    return sp;
  }
  const NavQueryStatus sa = attitudes_.query(stamp, a);
  if (sa != NavQueryStatus::Ok) {
    if (sa == NavQueryStatus::EmptyBuffer || sa == NavQueryStatus::NoBracket ||
      sa == NavQueryStatus::IntervalTooLarge)
    {
      return NavQueryStatus::MissingAttitude;
    }
    return sa;
  }
  out.stamp = stamp;
  out.p_MB = p.p_M;
  out.q_MB = a.q_MB;
  return NavQueryStatus::Ok;
}

}  // namespace vmt
