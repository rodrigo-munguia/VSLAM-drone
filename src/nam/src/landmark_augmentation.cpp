#include "landmark_augmentation.hpp"

#include "augmented_state_layout.hpp"
#include "navigation_filter.hpp"
#include "quaternion_math.hpp"

#include <cmath>
#include <unordered_set>

namespace nam
{
namespace
{

LandmarkAugmentResult fail_augment(LandmarkAugmentStatus status)
{
  LandmarkAugmentResult r;
  r.status = status;
  return r;
}

LandmarkRemoveResult fail_remove(LandmarkRemoveStatus status)
{
  LandmarkRemoveResult r;
  r.status = status;
  return r;
}

bool symmetric_within_tol(const arma::mat & M, double tol)
{
  const double scale = std::max(1.0, arma::abs(M).max());
  return arma::abs(M - M.t()).max() <= tol * scale;
}

bool psd_within_tol(const arma::mat & P, double tol)
{
  const arma::mat Ps = 0.5 * (P + P.t());
  arma::vec eigval;
  if (!arma::eig_sym(eigval, Ps)) {
    return false;
  }
  const double scale = std::max(1.0, arma::abs(eigval).max());
  return eigval.min() >= -tol * scale;
}

bool max_landmark_dim_representable(std::size_t max_landmarks)
{
  const std::size_t nav = static_cast<std::size_t>(kNavStateDim);
  const std::size_t tail = max_landmarks * static_cast<std::size_t>(kLandmarkDim);
  return nav + tail >= nav;
}

}  // namespace

bool assemble_augmented_landmark_covariance(
  const arma::mat & P,
  const arma::mat & C,
  const arma::mat & P_new,
  arma::mat & P_aug_out)
{
  if (P.n_rows != P.n_cols || P_new.n_rows != 3 || P_new.n_cols != 3) {
    return false;
  }
  const arma::uword D = P.n_rows;
  if (C.n_rows != D || C.n_cols != 3) {
    return false;
  }
  P_aug_out.set_size(D + 3, D + 3);
  P_aug_out.zeros();
  P_aug_out.submat(0, 0, D - 1, D - 1) = P;
  P_aug_out.submat(0, D, D - 1, D + 2) = C;
  P_aug_out.submat(D, 0, D + 2, D - 1) = C.t();
  P_aug_out.submat(D, D, D + 2, D + 2) = P_new;
  P_aug_out = 0.5 * (P_aug_out + P_aug_out.t());
  return true;
}

bool landmark_augment_quaternion_cross_ok(
  const arma::vec & navigation_state_prefix,
  const arma::mat & cross_covariance_D_by_3,
  double radial_tol)
{
  // Accept D×3 (single) or D×3L (grouped births).
  if (static_cast<int>(navigation_state_prefix.n_elem) < kNavStateDim ||
      cross_covariance_D_by_3.n_cols == 0 ||
      (cross_covariance_D_by_3.n_cols % 3) != 0)
  {
    return false;
  }
  const arma::vec q = navigation_state_prefix.subvec(0, 3);
  for (arma::uword j = 0; j < cross_covariance_D_by_3.n_cols; ++j) {
    const double radial =
      arma::as_scalar(q.t() * cross_covariance_D_by_3.submat(0, j, 3, j));
    if (std::abs(radial) > radial_tol) {
      return false;
    }
  }
  return true;
}

bool validate_landmark_covariance_block(const arma::mat & P_lm_3_by_3)
{
  if (P_lm_3_by_3.n_rows != 3 || P_lm_3_by_3.n_cols != 3 || !is_finite_mat(P_lm_3_by_3)) {
    return false;
  }
  if (!symmetric_within_tol(P_lm_3_by_3, kCovSymmetryTol)) {
    return false;
  }
  return psd_within_tol(P_lm_3_by_3, kCovPsdTol);
}

bool validate_augmented_covariance_candidate(const arma::mat & P_aug)
{
  if (P_aug.n_rows != P_aug.n_cols || !is_finite_mat(P_aug)) {
    return false;
  }
  if (!symmetric_within_tol(P_aug, kCovSymmetryTol)) {
    return false;
  }
  return psd_within_tol(P_aug, kCovPsdTol);
}

bool build_navigation_dependent_landmark_covariance(
  const arma::mat & P,
  const arma::mat & J_navigation_3_by_13,
  const arma::mat & conditional_covariance_3_by_3,
  arma::mat & cross_covariance_out,
  arma::mat & landmark_covariance_out)
{
  if (P.n_rows != P.n_cols || J_navigation_3_by_13.n_rows != 3 ||
      J_navigation_3_by_13.n_cols != kNavStateDim ||
      conditional_covariance_3_by_3.n_rows != 3 ||
      conditional_covariance_3_by_3.n_cols != 3) {
    return false;
  }
  if (!is_finite_mat(P) || !is_finite_mat(J_navigation_3_by_13) ||
      !is_finite_mat(conditional_covariance_3_by_3)) {
    return false;
  }
  if (!validate_landmark_covariance_block(conditional_covariance_3_by_3)) {
    return false;
  }

  cross_covariance_out = P.cols(0, kNavStateDim - 1) * J_navigation_3_by_13.t();

  const arma::mat P_rr =
    P.submat(0, 0, kNavStateDim - 1, kNavStateDim - 1);
  landmark_covariance_out =
    J_navigation_3_by_13 * P_rr * J_navigation_3_by_13.t() + conditional_covariance_3_by_3;
  landmark_covariance_out = 0.5 * (landmark_covariance_out + landmark_covariance_out.t());
  return validate_landmark_covariance_block(landmark_covariance_out) &&
         is_finite_mat(cross_covariance_out);
}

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
  std::vector<LandmarkSlot> & slots_out)
{
  if (!initialized) {
    return fail_augment(LandmarkAugmentStatus::Uninitialized);
  }
  if (landmark_id == 0 || !landmark_position.is_finite() ||
      !max_landmark_dim_representable(max_landmarks)) {
    return fail_augment(LandmarkAugmentStatus::InvalidInput);
  }
  for (const LandmarkSlot & slot : slots) {
    if (slot.id == landmark_id) {
      return fail_augment(LandmarkAugmentStatus::DuplicateIdentity);
    }
  }
  if (slots.size() >= max_landmarks) {
    return fail_augment(LandmarkAugmentStatus::CapacityExceeded);
  }

  const arma::uword D = x.n_elem;
  if (P.n_rows != D || P.n_cols != D || cross_covariance.n_rows != D ||
      cross_covariance.n_cols != 3) {
    return fail_augment(LandmarkAugmentStatus::InvalidInput);
  }
  if (!is_finite_vec(x) || !is_finite_mat(P) || !is_finite_mat(cross_covariance)) {
    return fail_augment(LandmarkAugmentStatus::InvalidInput);
  }
  if (!validate_landmark_covariance_block(landmark_covariance)) {
    return fail_augment(LandmarkAugmentStatus::CovarianceRejected);
  }
  if (!landmark_augment_quaternion_cross_ok(x.subvec(0, kNavStateDim - 1), cross_covariance)) {
    return fail_augment(LandmarkAugmentStatus::CovarianceRejected);
  }

  arma::mat P_aug;
  if (!assemble_augmented_landmark_covariance(P, cross_covariance, landmark_covariance, P_aug)) {
    return fail_augment(LandmarkAugmentStatus::InvalidInput);
  }
  if (!validate_augmented_covariance_candidate(P_aug)) {
    return fail_augment(LandmarkAugmentStatus::CovarianceRejected);
  }

  arma::vec x_candidate(D + 3);
  x_candidate.subvec(0, D - 1) = x;
  x_candidate.subvec(D, D + 2) = landmark_position;

  std::vector<LandmarkSlot> slots_candidate = slots;
  slots_candidate.push_back(LandmarkSlot{landmark_id});

  if (!validate_augmented_estimate_candidate(x_candidate, P_aug, slots_candidate)) {
    return fail_augment(LandmarkAugmentStatus::CovarianceRejected);
  }

  x_out = std::move(x_candidate);
  P_out = std::move(P_aug);
  slots_out = std::move(slots_candidate);

  LandmarkAugmentResult ok;
  ok.status = LandmarkAugmentStatus::Accepted;
  return ok;
}

LandmarkRemoveResult try_commit_landmark_removal(
  bool initialized,
  const arma::vec & x,
  const arma::mat & P,
  const std::vector<LandmarkSlot> & slots,
  const std::vector<LandmarkId> & remove_ids,
  arma::vec & x_out,
  arma::mat & P_out,
  std::vector<LandmarkSlot> & slots_out)
{
  if (!initialized) {
    return fail_remove(LandmarkRemoveStatus::Uninitialized);
  }
  if (remove_ids.empty()) {
    x_out = x;
    P_out = P;
    slots_out = slots;
    LandmarkRemoveResult ok;
    ok.status = LandmarkRemoveStatus::Accepted;
    return ok;
  }

  std::unordered_set<LandmarkId> request_ids;
  for (LandmarkId id : remove_ids) {
    if (id == 0) {
      return fail_remove(LandmarkRemoveStatus::InvalidInput);
    }
    if (!request_ids.insert(id).second) {
      return fail_remove(LandmarkRemoveStatus::DuplicateRequest);
    }
  }

  std::unordered_set<LandmarkId> active_ids;
  for (const LandmarkSlot & slot : slots) {
    active_ids.insert(slot.id);
  }
  for (LandmarkId id : remove_ids) {
    if (active_ids.find(id) == active_ids.end()) {
      return fail_remove(LandmarkRemoveStatus::UnknownIdentity);
    }
  }

  std::vector<arma::uword> retain;
  retain.reserve(static_cast<std::size_t>(x.n_elem));
  for (arma::uword i = 0; i < static_cast<arma::uword>(kNavStateDim); ++i) {
    retain.push_back(i);
  }

  std::vector<LandmarkSlot> retained_slots;
  for (std::size_t s = 0; s < slots.size(); ++s) {
    if (request_ids.find(slots[s].id) != request_ids.end()) {
      continue;
    }
    retained_slots.push_back(slots[s]);
    const std::size_t i0 = landmark_state_index0(s);
    for (std::size_t k = 0; k < static_cast<std::size_t>(kLandmarkDim); ++k) {
      retain.push_back(static_cast<arma::uword>(i0 + k));
    }
  }

  const arma::uvec idx(retain);
  x_out = x(idx);
  P_out = P(idx, idx);
  slots_out = std::move(retained_slots);

  if (!validate_augmented_estimate_candidate(x_out, P_out, slots_out)) {
    return fail_remove(LandmarkRemoveStatus::InvalidInput);
  }

  LandmarkRemoveResult ok;
  ok.status = LandmarkRemoveStatus::Accepted;
  return ok;
}

}  // namespace nam