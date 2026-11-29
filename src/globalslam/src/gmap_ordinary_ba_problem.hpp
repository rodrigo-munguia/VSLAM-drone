#ifndef GMAP_ORDINARY_BA_PROBLEM_HPP
#define GMAP_ORDINARY_BA_PROBLEM_HPP

#include <algorithm>
#include <unordered_set>
#include <vector>

#include "gmap_landmark_identity.hpp"
#include "parameters.hpp"

namespace gmap_ordinary_ba
{

struct Observation
{
  std::size_t landmark_slot;
  LandmarkId landmark_id;
  std::size_t uv_index;
};

struct Pose
{
  int slot;
  double prior_divisor;
  std::vector<Observation> observations;
};

struct Problem
{
  std::vector<Pose> poses;
  std::vector<int> visibility_added;
  std::vector<int64_t> landmark_slots;
};

/** The strict stop after count > budget is intentional legacy behavior. */
inline std::vector<int> oldest_linked(
  const GLOBAL_MAP & map, int tip, int budget, int min_strength)
{
  std::vector<int> result;
  for (int i = 0; i < tip; ++i) {
    if (static_cast<int>(map.Vgraph.at(tip, i)) > min_strength) {
      result.push_back(i);
      if (static_cast<int>(result.size()) > budget) {
        break;
      }
    }
  }
  return result;
}

template<typename Missing>
Problem describe(const GLOBAL_MAP & map, const parameters & par, Missing on_missing)
{
  Problem problem;
  const int n = static_cast<int>(map.KeyFDATA.size());
  int tip = n - 1;
  const int capacity = par.BA_max_n_kf_optimized;
  const int latest = std::min(par.BA_min_n_latest_kf_to_optimize, capacity);
  if (latest < capacity) {
    problem.visibility_added = oldest_linked(map, tip, capacity - (latest + 1), 2);
  }
  auto selected = problem.visibility_added;
  while (static_cast<int>(selected.size()) < std::min(n, capacity)) {
    if (std::find(selected.begin(), selected.end(), tip) == selected.end()) {
      selected.push_back(tip);
    }
    --tip;
  }
  std::sort(selected.begin(), selected.end());
  std::unordered_set<std::size_t> points;
  for (int slot : selected) {
    const auto order = problem.poses.size();
    auto & pose = problem.poses.emplace_back(Pose{
      slot, order == 0 ? 10000.0 : order == 1 ? 10.0 : 1.0, {}});
    const auto & frame = map.KeyFDATA[slot];
    pose.observations.reserve(frame.Matched_landmark_ids.size());
    for (std::size_t j = 0; j < frame.Matched_landmark_ids.size(); ++j) {
      const auto lid = frame.Matched_landmark_ids[j];
      std::size_t landmark_slot = 0;
      if (!gmap_landmark_id::resolve_landmark_index(map, lid, landmark_slot)) {
        on_missing(lid);
        continue;
      }
      pose.observations.push_back({landmark_slot, lid, j});
      if (points.insert(landmark_slot).second) {
        problem.landmark_slots.push_back(static_cast<int64_t>(landmark_slot));
      }
    }
  }
  return problem;
}

inline Problem describe(const GLOBAL_MAP & map, const parameters & par)
{
  return describe(map, par, [](LandmarkId) {});
}

}  // namespace gmap_ordinary_ba

#endif
