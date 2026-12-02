#ifndef GLOBALSLAM_CLOOP_REVISIT_SCHEDULER_HPP_
#define GLOBALSLAM_CLOOP_REVISIT_SCHEDULER_HPP_

#include <algorithm>
#include <array>
#include <chrono>
#include <deque>
#include <functional>
#include <limits>
#include <tuple>
#include <vector>

#include <opencv2/features2d.hpp>

#include "gmap_admitted_cloop_queue.hpp"
#include "../../common/landmark_id.hpp"

namespace globalslam::cloop_revisit
{

using Clock = std::chrono::steady_clock;
using Provenance = gmap_admitted_cloop::Eligibility;

inline constexpr std::size_t query_capacity = 8;
inline constexpr std::size_t candidate_capacity = 12;
inline constexpr std::size_t retry_capacity = 24;
inline constexpr uint64_t max_age = 32;
inline constexpr uint64_t fairness_age = 8;
inline constexpr auto residence = std::chrono::seconds(30);

struct LaunchBudget
{
  int remaining;
  Clock::time_point deadline;
  std::function<Clock::time_point()> now{Clock::now};

  bool ready(Clock::time_point time) const
  {
    return remaining > 0 && time < deadline;
  }

  bool ready() const { return ready(now()); }
  bool take() { return take(now()); }
  bool expired() const { return now() >= deadline; }

  bool take(Clock::time_point time)
  {
    if (!ready(time)) {
      return false;
    }
    --remaining;
    return true;
  }
};

struct Query
{
  Provenance original;
  uint64_t ordinal{0};
  Clock::time_point arrival;
  uint64_t priority_id{0};
  double spatial_rank{std::numeric_limits<double>::infinity()};
  uint64_t broad_after{0};
  bool priority_done{false};
  std::vector<cv::KeyPoint> points;
  cv::Mat descriptors;
  uint64_t acquisition_query{0};
};

struct Correspondence
{
  LandmarkId landmark;
  cv::Point2d pixel;
};

struct Candidate
{
  Provenance original;
  uint64_t ordinal;
  Clock::time_point arrival;
  uint64_t historical;
  uint64_t map_sequence;
  bool broad;
  std::vector<Correspondence> matches;
  uint64_t acquisition_appearance{0};
};

using Evidence = std::vector<std::tuple<uint64_t, int, int>>;

inline Evidence quantized_evidence(const std::vector<Correspondence> & matches)
{
  Evidence evidence;
  evidence.reserve(matches.size());
  for (const auto & match : matches) {
    evidence.emplace_back(
      match.landmark.value, static_cast<int>(match.pixel.x / 8),
      static_cast<int>(match.pixel.y / 8));
  }
  std::sort(evidence.begin(), evidence.end());
  return evidence;
}

inline bool comparable_evidence(const Evidence & a, const Evidence & b)
{
  auto left = a.begin();
  auto right = b.begin();
  std::size_t common = 0;
  while (left != a.end() && right != b.end()) {
    if (*left < *right) {
      ++left;
    } else if (*right < *left) {
      ++right;
    } else {
      ++common;
      ++left;
      ++right;
    }
  }
  // Allow matcher sampling variation while requiring shared landmark and
  // pixel evidence; unrelated births/culls alone are not a viewpoint signal.
  const auto larger = std::max(a.size(), b.size());
  return larger > 0 && common * 5 >= larger * 4;
}

struct Retry
{
  uint64_t historical;
  uint64_t ordinal;
  Evidence evidence;
};

enum class EventType : std::size_t
{
  Admitted, Offered, Screened, Ineligible, QueryRetained, QueryDeferred, QueryPartial,
  QueryComplete, QueryOverflow, QueryExpired, QueryObsolete, AppearanceDeferred,
  Metadata, Enumeration, ImageExtract, Orb, Descriptors, MatchPriority, MatchBroad,
  CandidateRetained, CandidateDuplicate, CandidateOverflow, CandidateExpired,
  CandidateObsolete, RetrySuppressed, Geometry, StaleEvidence, PnpDeferred, Pnp,
  GeometricReject, ProposalBusy, Published, AuthoritativeOutcome, Turn, QueryStarted,
  CandidateDiscovered, CandidateStarted, CandidateMaintenance, Acquired, Count
};

struct Event
{
  EventType type;
  uint64_t closing;
  uint64_t historical;
  uint64_t lifetime;
  uint64_t generation;
  uint64_t ordinal;
  uint64_t elapsed_ns;
  uint64_t map_sequence;
  uint64_t proposal;
  uint64_t work_units;
  const char * outcome;
  std::size_t pending_queries;
  std::size_t pending_candidates;
};

class State
{
public:
  uint64_t ordinal{0};
  std::vector<Query> queries;
  std::vector<Candidate> candidates;
  std::deque<Retry> retries;
  std::array<uint64_t, static_cast<std::size_t>(EventType::Count)> counts{};
  std::size_t query_peak{0};
  std::size_t candidate_peak{0};
  uint64_t lsh_runs{0};
  bool trace{false};
  uint64_t lost_trace_rows{0};
  std::vector<Event> events;

  void note(EventType type, const Provenance & e = {}, uint64_t historical = 0,
    uint64_t age_origin = 0, uint64_t elapsed_ns = 0, uint64_t sequence = 0,
    uint64_t proposal = 0, uint64_t work_units = 0, const char * outcome = "")
  {
    ++counts[static_cast<std::size_t>(type)];
    if (trace) {
      if (events.size() < 512) {
        events.push_back({type, e.keyframe_id, historical, e.map_lifetime,
          e.closing_query_generation, age_origin, elapsed_ns, sequence,
          proposal, work_units, outcome, queries.size(), candidates.size()});
      } else {
        ++lost_trace_rows;
      }
    }
  }

  bool aged(uint64_t origin, Clock::time_point arrival, Clock::time_point now) const
  {
    return ordinal - origin >= max_age || now - arrival >= residence;
  }

  bool prefers(const Query & a, const Query & b) const
  {
    const bool a_old = ordinal - a.ordinal >= fairness_age;
    const bool b_old = ordinal - b.ordinal >= fairness_age;
    if (a_old != b_old) {
      return a_old;
    }
    if (!a_old && a.spatial_rank != b.spatial_rank) {
      return a.spatial_rank < b.spatial_rank;
    }
    return a.ordinal < b.ordinal;
  }

  void retain(Query query)
  {
    if (queries.size() == query_capacity) {
      auto worst = std::max_element(queries.begin(), queries.end(),
        [this](const Query & a, const Query & b) { return prefers(a, b); });
      if (!prefers(query, *worst)) {
        note(EventType::QueryOverflow, query.original, 0, query.ordinal);
        return;
      }
      note(EventType::QueryOverflow, worst->original, 0, worst->ordinal);
      queries.erase(worst);
    }
    queries.push_back(std::move(query));
    query_peak = std::max(query_peak, queries.size());
  }

  static bool prefers(const Candidate & a, const Candidate & b)
  {
    if (a.matches.size() != b.matches.size()) {
      return a.matches.size() > b.matches.size();
    }
    return std::tie(a.ordinal, a.historical) < std::tie(b.ordinal, b.historical);
  }

  void retain(Candidate candidate)
  {
    const auto equivalent = [&candidate](const Candidate & entry) {
        return entry.original.keyframe_id == candidate.original.keyframe_id &&
               entry.historical == candidate.historical &&
               entry.original.map_lifetime == candidate.original.map_lifetime &&
               entry.original.closing_query_generation ==
               candidate.original.closing_query_generation;
      };
    if (std::any_of(candidates.begin(), candidates.end(), equivalent)) {
      note(EventType::CandidateDuplicate, candidate.original, candidate.historical, candidate.ordinal);
      return;
    }
    if (candidates.size() == candidate_capacity) {
      // Prefer replacing overlapping hypotheses before independent historical IDs.
      auto worst = candidates.end();
      for (auto it = candidates.begin(); it != candidates.end(); ++it) {
        if (it->historical == candidate.historical &&
          (worst == candidates.end() || prefers(*worst, *it)))
        {
          worst = it;
        }
      }
      if (worst == candidates.end()) {
        worst = std::max_element(candidates.begin(), candidates.end(),
          [](const Candidate & a, const Candidate & b) { return prefers(a, b); });
      }
      if (!prefers(candidate, *worst)) {
        note(EventType::CandidateOverflow, candidate.original, candidate.historical, candidate.ordinal);
        return;
      }
      note(EventType::CandidateOverflow, worst->original, worst->historical, worst->ordinal);
      candidates.erase(worst);
    }
    note(EventType::CandidateRetained, candidate.original, candidate.historical,
      candidate.ordinal, 0, candidate.map_sequence);
    candidates.push_back(std::move(candidate));
    candidate_peak = std::max(candidate_peak, candidates.size());
  }

  bool suppressed(uint64_t historical, const Evidence & evidence) const
  {
    return std::any_of(retries.begin(), retries.end(), [&](const Retry & retry) {
      return retry.historical == historical && ordinal - retry.ordinal < max_age &&
             comparable_evidence(retry.evidence, evidence);
    });
  }

  void remember(uint64_t historical, Evidence evidence)
  {
    if (retries.size() == retry_capacity) {
      retries.pop_front();
    }
    retries.push_back({historical, ordinal, std::move(evidence)});
  }

  void invalidate()
  {
    for (const auto & query : queries) {
      note(EventType::QueryObsolete, query.original, 0, query.ordinal);
    }
    for (const auto & candidate : candidates) {
      note(EventType::CandidateObsolete, candidate.original, candidate.historical, candidate.ordinal);
    }
    queries.clear();
    candidates.clear();
    retries.clear();
  }
};

}  // namespace globalslam::cloop_revisit
#endif
