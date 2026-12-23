#include "augmented_state_layout.hpp"

#include "covariance_math.hpp"
#include "navigation_filter.hpp"
#include "quaternion_math.hpp"

#include <cmath>
#include <unordered_set>

namespace nam
{
namespace
{

bool covariance_is_symmetric(const arma::mat & M, double tol)
{
  const double scale = std::max(1.0, arma::abs(M).max());
  return arma::abs(M - M.t()).max() <= tol * scale;
}

bool covariance_is_psd(const arma::mat & P, double tol)
{
  const arma::mat Ps = 0.5 * (P + P.t());
  arma::vec eigval;
  if (!arma::eig_sym(eigval, Ps)) {
    return false;
  }
  const double scale = std::max(1.0, arma::abs(eigval).max());
  return eigval.min() >= -tol * scale;
}

}  // namespace

NavigationState navigation_prefix(const arma::vec & augmented_state)
{
  if (static_cast<int>(augmented_state.n_elem) < kNavStateDim) {
    return NavigationState();
  }
  return NavigationState(augmented_state.subvec(0, kNavStateDim - 1));
}

bool augmented_state_dimension_valid(std::size_t state_dim)
{
  if (state_dim < static_cast<std::size_t>(kNavStateDim)) {
    return false;
  }
  const std::size_t tail = state_dim - static_cast<std::size_t>(kNavStateDim);
  return (tail % static_cast<std::size_t>(kLandmarkDim)) == 0;
}

bool augmented_layout_consistent(
  std::size_t state_dim,
  std::size_t covariance_rows,
  std::size_t landmark_slot_count)
{
  if (!augmented_state_dimension_valid(state_dim)) {
    return false;
  }
  if (covariance_rows != state_dim) {
    return false;
  }
  return landmark_count_from_state_dim(state_dim) == landmark_slot_count;
}

bool landmark_slots_layout_valid(
  const std::vector<LandmarkSlot> & slots,
  std::size_t state_dim)
{
  if (!augmented_state_dimension_valid(state_dim)) {
    return false;
  }
  if (slots.size() != landmark_count_from_state_dim(state_dim)) {
    return false;
  }
  std::unordered_set<LandmarkId> ids;
  for (const LandmarkSlot & slot : slots) {
    if (slot.id == 0) {
      return false;
    }
    if (!ids.insert(slot.id).second) {
      return false;
    }
  }
  return true;
}

bool validate_augmented_estimate_candidate(
  const arma::vec & x,
  const arma::mat & P,
  const std::vector<LandmarkSlot> & slots)
{
  const std::size_t D = static_cast<std::size_t>(x.n_elem);
  if (!augmented_layout_consistent(D, static_cast<std::size_t>(P.n_rows), slots.size())) {
    return false;
  }
  if (static_cast<std::size_t>(P.n_cols) != D) {
    return false;
  }
  if (!is_finite_vec(x) || !is_finite_mat(P)) {
    return false;
  }
  if (!landmark_slots_layout_valid(slots, D)) {
    return false;
  }

  NavigationState nav = navigation_prefix(x);
  if (!nav.has_exact_nav_dimension() || !nav.is_finite() || !nav.quaternion_norm_ok()) {
    return false;
  }

  if (!covariance_is_symmetric(P, kCovSymmetryTol)) {
    return false;
  }
  if (!covariance_is_psd(P, kCovPsdTol)) {
    return false;
  }

  const arma::vec q = x.subvec(0, 3);
  if (std::abs(arma::norm(q) - 1.0) > kUnitQuatTol) {
    return false;
  }

  return true;
}

}  // namespace nam