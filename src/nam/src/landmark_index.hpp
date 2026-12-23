#ifndef NAM_LANDMARK_INDEX_HPP
#define NAM_LANDMARK_INDEX_HPP

// Stable landmark identity and slot ordering for augmented-state layout (NAM-A2b.1).

#include "nam_types.hpp"

#include <cstdint>
#include <vector>

namespace nam
{

constexpr int kLandmarkDim = 3;

// Default simultaneous landmark capacity (NAM-A2b.3); also in NamConfig YAML.
constexpr int kDefaultMaxLandmarks = 100;

using LandmarkId = std::uint64_t;

// Logical landmark identity. State index for slot i is 13 + 3*i (contiguous append order).
struct LandmarkSlot
{
  LandmarkId id = 0;
};

inline std::size_t landmark_count_from_state_dim(std::size_t state_dim)
{
  if (state_dim < static_cast<std::size_t>(kNavStateDim)) {
    return 0;
  }
  const std::size_t tail = state_dim - static_cast<std::size_t>(kNavStateDim);
  return tail / static_cast<std::size_t>(kLandmarkDim);
}

inline std::size_t state_dim_from_landmark_count(std::size_t landmark_count)
{
  return static_cast<std::size_t>(kNavStateDim) +
         landmark_count * static_cast<std::size_t>(kLandmarkDim);
}

inline std::size_t landmark_state_index0(std::size_t slot_index)
{
  return static_cast<std::size_t>(kNavStateDim) +
         slot_index * static_cast<std::size_t>(kLandmarkDim);
}

}  // namespace nam

#endif  // NAM_LANDMARK_INDEX_HPP