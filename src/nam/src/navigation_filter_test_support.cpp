#include "navigation_filter_test_support.hpp"

#include "augmented_state_layout.hpp"

namespace nam
{

bool NavigationFilterTestSupport::assign_validated_synthetic_estimate(
  NavigationFilter & filter,
  arma::vec x,
  arma::mat P,
  std::vector<LandmarkSlot> slots)
{
  return filter.assign_validated_estimate_for_test(
    std::move(x), std::move(P), std::move(slots));
}

}  // namespace nam