#ifndef NAM_MEASUREMENT_CORRECTION_HPP
#define NAM_MEASUREMENT_CORRECTION_HPP

// Dimension-compatible external navigation EKF correction (NAM-A2b.2).
//
// Observation Jacobian H_R is m×13 on the navigation prefix only.
// Low-rank Joseph-equivalent covariance update:
//   C = P H^T  (via navigation columns)
//   P+ = P - K C^T - C K^T + K S K^T

#include "navigation_measurements.hpp"

#include <armadillo>

namespace nam
{

struct LinearMeasurementCorrectionConfig
{
  InnovationGatingConfig gating{};
  double meas_cov_pd_tol = 1e-12;
  double cov_symmetry_tol = 1e-10;
};

// Prior x, P unchanged on InvalidInput, Gated, or failure before commit.
MeasurementUpdateResult apply_nav_prefix_measurement_correction(
  const arma::vec & x_prior,
  const arma::mat & P_prior,
  const arma::vec & innovation,
  const arma::mat & H_nav,
  const arma::mat & R,
  const LinearMeasurementCorrectionConfig & cfg,
  arma::vec & x_out,
  arma::mat & P_out);

}  // namespace nam

#endif  // NAM_MEASUREMENT_CORRECTION_HPP