#ifndef NAM_LANDMARK_AUGMENTATION_HPP
#define NAM_LANDMARK_AUGMENTATION_HPP

// Cartesian landmark covariance augmentation (NAM-A2b.3).
//
// General form:
//   x_aug = [x; m_new]
//   P_aug = [ P   C   ]
//           [ C^T P_new ]
//
// Navigation-dependent cross-covariance (caller supplies mean and J_R at current state):
//   C = P(:, nav) J_R^T
//   P_new = J_R P_RR J_R^T + R_conditional
//
// Removal marginalizes by retaining principal submatrices (no Schur complement).

#include "landmark_index.hpp"

#include <armadillo>
#include <cstddef>
#include <vector>

namespace nam
{

constexpr double kLandmarkAugmentQuatRadialCrossTol = 1e-8;

enum class LandmarkAugmentStatus
{
  Accepted = 0,
  Uninitialized,
  InvalidInput,
  DuplicateIdentity,
  CapacityExceeded,
  CovarianceRejected
};

struct LandmarkAugmentResult
{
  LandmarkAugmentStatus status = LandmarkAugmentStatus::InvalidInput;
};

enum class LandmarkRemoveStatus
{
  Accepted = 0,
  Uninitialized,
  InvalidInput,
  UnknownIdentity,
  DuplicateRequest
};

struct LandmarkRemoveResult
{
  LandmarkRemoveStatus status = LandmarkRemoveStatus::InvalidInput;
};

// Stack [P, C; C^T, P_new] without modifying inputs.
bool assemble_augmented_landmark_covariance(
  const arma::mat & P,
  const arma::mat & C,
  const arma::mat & P_new,
  arma::mat & P_aug_out);

// Quaternion rows of C must satisfy q^T C_qj ≈ 0 for each landmark column j.
bool landmark_augment_quaternion_cross_ok(
  const arma::vec & navigation_state_prefix,
  const arma::mat & cross_covariance_D_by_3,
  double radial_tol = kLandmarkAugmentQuatRadialCrossTol);

bool validate_landmark_covariance_block(const arma::mat & P_lm_3_by_3);

bool validate_augmented_covariance_candidate(const arma::mat & P_aug);

// Navigation-dependent blocks before general augmentation commit.
bool build_navigation_dependent_landmark_covariance(
  const arma::mat & P,
  const arma::mat & J_navigation_3_by_13,
  const arma::mat & conditional_covariance_3_by_3,
  arma::mat & cross_covariance_out,
  arma::mat & landmark_covariance_out);

LandmarkAugmentResult try_commit_landmark_augmentation(
  bool initialized,
  std::size_t max_landmarks,
  const arma::vec & x,
  const arma::mat & P,
  const std::vector<LandmarkSlot> & slots,
  LandmarkId landmark_id,
  const arma::vec::fixed<3> & landmark_position,
  const arma::mat & cross_covariance,
  const arma::mat & landmark_covariance,
  arma::vec & x_out,
  arma::mat & P_out,
  std::vector<LandmarkSlot> & slots_out);

LandmarkRemoveResult try_commit_landmark_removal(
  bool initialized,
  const arma::vec & x,
  const arma::mat & P,
  const std::vector<LandmarkSlot> & slots,
  const std::vector<LandmarkId> & remove_ids,
  arma::vec & x_out,
  arma::mat & P_out,
  std::vector<LandmarkSlot> & slots_out);

}  // namespace nam

#endif  // NAM_LANDMARK_AUGMENTATION_HPP