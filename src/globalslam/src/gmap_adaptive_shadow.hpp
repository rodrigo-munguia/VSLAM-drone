#ifndef GMAP_ADAPTIVE_SHADOW_HPP
#define GMAP_ADAPTIVE_SHADOW_HPP

#include <algorithm>
#include <cmath>
#include <chrono>
#include <cstdint>
#include <deque>
#include <vector>

#include "gmap_ordinary_ba_problem.hpp"

namespace gmap_adaptive_shadow
{
enum class Category { Graph, Consolidation, NoOp, Undetermined };
inline const char * name(Category c)
{
  switch (c) {
    case Category::Graph: return "GRAPH_CANDIDATE";
    case Category::Consolidation: return "CONSOLIDATION_CANDIDATE";
    case Category::NoOp: return "NO_OP_CANDIDATE";
    case Category::Undetermined: return "UNDETERMINED";
  }
  return "UNDETERMINED";
}

struct Decision
{
  Category category{Category::Undetermined};
  const char * reason{"unavailable_fit_or_pairing"};
};

struct Evidence
{
  double qc, gc, rg, rp, rc;
  bool reliable;
  bool region_known;
  std::size_t cross;
  bool complete_feasibility;
  std::size_t novel, insertable;
  bool all_already_present{false};
  bool identical_geometry{false};
};

inline Decision recommend(const Evidence & e)
{
  const bool geometry = std::isfinite(e.qc) && std::isfinite(e.gc) &&
    std::isfinite(e.rg) && std::isfinite(e.rp) && std::isfinite(e.rc);
  if (geometry && e.reliable && e.region_known && e.qc > 0 &&
    e.gc > 0 && e.rg > e.rc && e.cross == 0)
  {
    return {Category::Graph, "directional_support_no_verified_cross_factors"};
  }
  if (e.complete_feasibility && e.insertable > 0) {
    return {Category::Consolidation, "conflict_free_novel_mapping"};
  }
  if (geometry && e.reliable && e.region_known && e.qc == 0 &&
    e.gc == 0 && e.rg == e.rc && e.rp == e.rg &&
    e.complete_feasibility && e.novel == 0 && e.all_already_present && e.identical_geometry)
  {
    return {Category::NoOp, "identical_supported_geometry_no_novel_pairs"};
  }
  if (!geometry) {
    return {Category::Undetermined, "unavailable_geometry"};
  }
  if (!e.complete_feasibility) {
    return {Category::Undetermined, "incomplete_feasibility"};
  }
  if (!e.reliable) {
    return {Category::Undetermined, "insufficient_geometric_support"};
  }
  return {Category::Undetermined, "ambiguous_incremental_benefit"};
}

// GMAP worker only. Endpoint history and actual committed observation tracking
// are bounded, and never affect the operational decision.
struct Progress
{
  struct Entry
  {
    uint64_t proposal, closing, historical;
    std::vector<LandmarkId> ids, executed, accepted;
    uint64_t last_ba{0};
    bool last_accepted{false};
    bool truncated{false};
  };

  static constexpr std::size_t history_capacity = 32;
  static constexpr std::size_t observation_capacity = 512;
  uint64_t ba_sequence{0};
  uint64_t last_reported_ba{0};
  double ba_bookkeeping_us{0};
  std::deque<Entry> graph, consolidated;

  void remember(std::deque<Entry> & history, uint64_t proposal, uint64_t closing,
    uint64_t historical, std::vector<LandmarkId> ids = {})
  {
    const bool truncated = ids.size() > observation_capacity;
    if (truncated) { ids.resize(observation_capacity); }
    if (history.size() == history_capacity) { history.pop_front(); }
    history.push_back({proposal, closing, historical, std::move(ids), {}, {}, 0, false, truncated});
  }

  void ordinary_ba(const GLOBAL_MAP & map, const gmap_ordinary_ba::Problem & problem, bool accepted)
  {
    const auto start = std::chrono::steady_clock::now();
    ++ba_sequence;
    for (auto & entry : consolidated) {
      for (const auto & pose : problem.poses) {
        if (map.KeyFDATA[pose.slot].keyframe_id != entry.closing) { continue; }
        for (const auto & obs : pose.observations) {
          const auto id = obs.landmark_id;
          if (std::find(entry.ids.begin(), entry.ids.end(), id) == entry.ids.end()) { continue; }
          entry.last_ba = ba_sequence;
          entry.last_accepted = accepted;
          if (std::find(entry.executed.begin(), entry.executed.end(), id) == entry.executed.end()) {
            entry.executed.push_back(id);
          }
          if (accepted && std::find(entry.accepted.begin(), entry.accepted.end(), id) ==
            entry.accepted.end())
          {
            entry.accepted.push_back(id);
          }
        }
      }
    }
    ba_bookkeeping_us = std::chrono::duration<double, std::micro>(
      std::chrono::steady_clock::now() - start).count();
  }
};
}  // namespace gmap_adaptive_shadow
#endif
