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

// Read-only shadow overlay for a single closing KF. The solver uses no overlay.
struct AddedObservations
{
  int closing_slot;
  const std::vector<LandmarkId> & ids;
};

/** The strict stop after count > budget is intentional legacy behavior. */
inline std::vector<int> oldest_linked(
  const GLOBAL_MAP & map, int tip, int budget, int min_strength,
  const std::vector<int> * added_weights = nullptr)
{
  std::vector<int> result;
  for (int i = 0; i < tip; ++i) {
    if (static_cast<int>(map.Vgraph.at(tip, i)) +
      (added_weights ? (*added_weights)[i] : 0) > min_strength) {
      result.push_back(i);
      if (static_cast<int>(result.size()) > budget) {
        break;
      }
    }
  }
  return result;
}

template<typename Missing>
Problem describe(const GLOBAL_MAP & map, const parameters & par, Missing on_missing,
  const AddedObservations * added = nullptr)
{
  Problem problem;
  const int n = static_cast<int>(map.KeyFDATA.size());
  int tip = n - 1;
  const int capacity = par.BA_max_n_kf_optimized;
  const int latest = std::min(par.BA_min_n_latest_kf_to_optimize, capacity);
  if (latest < capacity) {
    std::vector<int> weights;
    if (added && !added->ids.empty()) {
      weights.resize(n);
      const std::unordered_set<LandmarkId> ids(added->ids.begin(), added->ids.end());
      for (int i = 0; i < tip; ++i) {
        if (added->closing_slot != tip && added->closing_slot != i) { continue; }
        const auto & other = map.KeyFDATA[added->closing_slot == tip ? i : tip];
        weights[i] = std::count_if(other.Matched_landmark_ids.begin(),
          other.Matched_landmark_ids.end(), [&](LandmarkId id) { return ids.count(id) != 0; });
      }
    }
    problem.visibility_added = oldest_linked(map, tip, capacity - (latest + 1), 2,
      weights.empty() ? nullptr : &weights);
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
    const auto existing = frame.Matched_landmark_ids.size();
    const bool append = added && added->closing_slot == slot;
    const auto count = existing + (append ? added->ids.size() : 0);
    for (std::size_t j = 0; j < count; ++j) {
      const auto lid = j < existing ? frame.Matched_landmark_ids[j] : added->ids[j - existing];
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
