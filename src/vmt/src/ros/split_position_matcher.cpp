#include "ros/split_position_matcher.hpp"

#include <cmath>
#include <cstdlib>

namespace vmt
{

SplitPositionMatcher::SplitPositionMatcher(
  const SplitPositionMatcherConfig & config)
: config_(config)
{
}

void SplitPositionMatcher::clear()
{
  pending_xy_.clear();
  pending_alt_.clear();
}

void SplitPositionMatcher::trim()
{
  while (pending_xy_.size() > config_.max_pending) {
    pending_xy_.pop_front();
    ++unmatched_dropped_;
  }
  while (pending_alt_.size() > config_.max_pending) {
    pending_alt_.pop_front();
    ++unmatched_dropped_;
  }
}

std::optional<SplitMatchResult> SplitPositionMatcher::try_match_xy(
  const XySample & xy)
{
  for (auto it = pending_alt_.begin(); it != pending_alt_.end(); ++it) {
    const Timestamp delta =
      (xy.stamp >= it->stamp) ? (xy.stamp - it->stamp) : (it->stamp - xy.stamp);
    if (delta <= config_.max_stamp_delta_ns) {
      SplitMatchResult r;
      r.status = SplitMatchStatus::Matched;
      r.position.stamp = xy.stamp;  // prefer XY stamp; equal under exact match
      if (config_.max_stamp_delta_ns == 0) {
        r.position.stamp = xy.stamp;
      } else {
        // Use the later of the two when a small delta is allowed.
        r.position.stamp = (xy.stamp >= it->stamp) ? xy.stamp : it->stamp;
      }
      r.position.p_M = Vec3d(
        xy.x, xy.y, it->z - config_.vertical_reference_offset_m);
      pending_alt_.erase(it);
      return r;
    }
  }
  return std::nullopt;
}

std::optional<SplitMatchResult> SplitPositionMatcher::try_match_alt(
  const AltSample & alt)
{
  for (auto it = pending_xy_.begin(); it != pending_xy_.end(); ++it) {
    const Timestamp delta =
      (alt.stamp >= it->stamp) ? (alt.stamp - it->stamp) : (it->stamp - alt.stamp);
    if (delta <= config_.max_stamp_delta_ns) {
      SplitMatchResult r;
      r.status = SplitMatchStatus::Matched;
      r.position.stamp =
        (config_.max_stamp_delta_ns == 0) ? alt.stamp :
        ((alt.stamp >= it->stamp) ? alt.stamp : it->stamp);
      r.position.p_M = Vec3d(
        it->x, it->y, alt.z - config_.vertical_reference_offset_m);
      pending_xy_.erase(it);
      return r;
    }
  }
  return std::nullopt;
}

SplitMatchResult SplitPositionMatcher::push_xy(
  Timestamp stamp, double x, double y)
{
  SplitMatchResult pending;
  pending.status = SplitMatchStatus::Pending;
  if (!timestamp_in_domain(stamp) || !std::isfinite(x) || !std::isfinite(y)) {
    pending.status = SplitMatchStatus::RejectedCapacity;
    return pending;
  }
  XySample sample{stamp, x, y};
  if (auto matched = try_match_xy(sample)) {
    return *matched;
  }
  pending_xy_.push_back(sample);
  trim();
  // If trim dropped this sample, still report Pending (diagnostic via counter).
  return pending;
}

SplitMatchResult SplitPositionMatcher::push_altitude(
  Timestamp stamp, double z)
{
  SplitMatchResult pending;
  pending.status = SplitMatchStatus::Pending;
  if (!timestamp_in_domain(stamp) || !std::isfinite(z)) {
    pending.status = SplitMatchStatus::RejectedCapacity;
    return pending;
  }
  AltSample sample{stamp, z};
  if (auto matched = try_match_alt(sample)) {
    return *matched;
  }
  pending_alt_.push_back(sample);
  trim();
  return pending;
}

}  // namespace vmt
