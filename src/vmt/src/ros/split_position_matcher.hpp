#ifndef VMT_SPLIT_POSITION_MATCHER_HPP
#define VMT_SPLIT_POSITION_MATCHER_HPP

// Development XY/Z composition outside vmt_core (VMT-IMPL-A7a).
// Matches /payload/external_position_xy with /payload/navigation_altitude
// by acquisition timestamp. Does not combine unrelated latest samples.

#include "nav_types.hpp"

#include <cstddef>
#include <deque>
#include <optional>

namespace vmt
{

struct SplitPositionMatcherConfig
{
  std::size_t max_pending = 64;
  // 0 = require exact stamp equality (verified payload publishes shared stamps).
  Timestamp max_stamp_delta_ns = 0;
  double vertical_reference_offset_m = 0.0;
};

enum class SplitMatchStatus
{
  Pending = 0,
  Matched = 1,
  RejectedCapacity = 2,
};

struct SplitMatchResult
{
  SplitMatchStatus status = SplitMatchStatus::Pending;
  TimestampedPosition position;
};

class SplitPositionMatcher
{
public:
  explicit SplitPositionMatcher(const SplitPositionMatcherConfig & config = {});

  void clear();
  std::size_t pending_xy() const { return pending_xy_.size(); }
  std::size_t pending_alt() const { return pending_alt_.size(); }
  std::uint64_t unmatched_dropped() const { return unmatched_dropped_; }

  // Insert XY (x,y) or altitude (z). Returns Matched when a pair is composed.
  SplitMatchResult push_xy(Timestamp stamp, double x, double y);
  SplitMatchResult push_altitude(Timestamp stamp, double z);

private:
  struct XySample
  {
    Timestamp stamp = 0;
    double x = 0.0;
    double y = 0.0;
  };
  struct AltSample
  {
    Timestamp stamp = 0;
    double z = 0.0;
  };

  std::optional<SplitMatchResult> try_match_xy(const XySample & xy);
  std::optional<SplitMatchResult> try_match_alt(const AltSample & alt);
  void trim();

  SplitPositionMatcherConfig config_;
  std::deque<XySample> pending_xy_;
  std::deque<AltSample> pending_alt_;
  std::uint64_t unmatched_dropped_ = 0;
};

}  // namespace vmt

#endif  // VMT_SPLIT_POSITION_MATCHER_HPP
