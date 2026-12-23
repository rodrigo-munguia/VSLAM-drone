#ifndef NAM_AUGMENTED_PREDICTION_HPP
#define NAM_AUGMENTED_PREDICTION_HPP

// Structured augmented covariance prediction (NAM-A2b.2).

#include "nam_types.hpp"
#include "navigation_model.hpp"
#include "navigation_process_noise.hpp"

#include <armadillo>

namespace nam
{

// Prior P must be D×D with D = 13 + 3N. F_R and Q_R are 13×13 at navigation prior.
bool predict_augmented_covariance(
  const arma::mat & P_prior,
  const arma::mat & F_R,
  const arma::mat & Q_R,
  arma::mat & P_predicted);

}  // namespace nam

#endif  // NAM_AUGMENTED_PREDICTION_HPP