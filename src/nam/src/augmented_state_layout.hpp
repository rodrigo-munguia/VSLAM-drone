#ifndef NAM_AUGMENTED_STATE_LAYOUT_HPP
#define NAM_AUGMENTED_STATE_LAYOUT_HPP

// Validation helpers for augmented estimator layout (NAM-A2b.1).

#include "landmark_index.hpp"
#include "nam_types.hpp"

#include <armadillo>
#include <vector>

namespace nam
{

// Extract the navigation prefix for validated navigation kernels (exactly 13-D).
NavigationState navigation_prefix(const arma::vec & augmented_state);

bool augmented_state_dimension_valid(std::size_t state_dim);

bool augmented_layout_consistent(
  std::size_t state_dim,
  std::size_t covariance_rows,
  std::size_t landmark_slot_count);

bool landmark_slots_layout_valid(
  const std::vector<LandmarkSlot> & slots,
  std::size_t state_dim);

bool validate_augmented_estimate_candidate(
  const arma::vec & x,
  const arma::mat & P,
  const std::vector<LandmarkSlot> & slots);

}  // namespace nam

#endif  // NAM_AUGMENTED_STATE_LAYOUT_HPP