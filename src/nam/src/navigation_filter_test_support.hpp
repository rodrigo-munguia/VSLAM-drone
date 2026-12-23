#ifndef NAM_NAVIGATION_FILTER_TEST_SUPPORT_HPP
#define NAM_NAVIGATION_FILTER_TEST_SUPPORT_HPP

// Narrow test-only assignment of validated synthetic augmented estimates (NAM-A2b.1).
// Production code must not call this API.

#include "landmark_index.hpp"
#include "navigation_filter.hpp"

#include <armadillo>
#include <vector>

namespace nam
{

class NavigationFilterTestSupport
{
public:
  // Atomically replaces the filter estimate when validation succeeds.
  static bool assign_validated_synthetic_estimate(
    NavigationFilter & filter,
    arma::vec x,
    arma::mat P,
    std::vector<LandmarkSlot> slots);
};

}  // namespace nam

#endif  // NAM_NAVIGATION_FILTER_TEST_SUPPORT_HPP