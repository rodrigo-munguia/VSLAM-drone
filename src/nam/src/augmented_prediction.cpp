#include "augmented_prediction.hpp"

#include "landmark_index.hpp"

namespace nam
{

bool predict_augmented_covariance(
  const arma::mat & P_prior,
  const arma::mat & F_R,
  const arma::mat & Q_R,
  arma::mat & P_predicted)
{
  if (static_cast<int>(F_R.n_rows) != kNavStateDim ||
      static_cast<int>(F_R.n_cols) != kNavStateDim ||
      static_cast<int>(Q_R.n_rows) != kNavStateDim ||
      static_cast<int>(Q_R.n_cols) != kNavStateDim) {
    return false;
  }
  if (P_prior.n_rows != P_prior.n_cols) {
    return false;
  }
  const arma::uword D = P_prior.n_rows;
  if (D < static_cast<arma::uword>(kNavStateDim)) {
    return false;
  }
  const arma::uword tail = D - static_cast<arma::uword>(kNavStateDim);
  if ((tail % static_cast<arma::uword>(kLandmarkDim)) != 0) {
    return false;
  }
  if (!is_finite_mat(P_prior) || !is_finite_mat(F_R) || !is_finite_mat(Q_R)) {
    return false;
  }

  P_predicted = P_prior;

  arma::mat P_RR_new = F_R * P_prior.submat(0, 0, kNavStateDim - 1, kNavStateDim - 1) * F_R.t() + Q_R;
  P_RR_new = 0.5 * (P_RR_new + P_RR_new.t());
  P_predicted.submat(0, 0, kNavStateDim - 1, kNavStateDim - 1) = P_RR_new;

  if (tail > 0) {
    const arma::mat P_RM = P_prior.submat(0, kNavStateDim, kNavStateDim - 1, D - 1);
    const arma::mat P_RM_new = F_R * P_RM;
    P_predicted.submat(0, kNavStateDim, kNavStateDim - 1, D - 1) = P_RM_new;
    P_predicted.submat(kNavStateDim, 0, D - 1, kNavStateDim - 1) = P_RM_new.t();
  }

  return is_finite_mat(P_predicted);
}

}  // namespace nam