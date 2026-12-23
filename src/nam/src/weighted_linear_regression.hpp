#ifndef NAM_WEIGHTED_LINEAR_REGRESSION_HPP
#define NAM_WEIGHTED_LINEAR_REGRESSION_HPP

// ROS-independent weighted linear regression at a reference epoch (NAM-A2a.6b2b.1a).
//
// Model (scalar):
//   y_i = y0 + slope * tau_i + ε_i
//
// where tau_i are relative times (e.g. (t_i - t0) in seconds). Uses a centered
// weighted formulation for numerical stability — no explicit 2×2 inversion.
//
// Weights must be strictly positive and finite. Adaptation of the LocalSLAM
// Mode 1 / A2 WLS strategy; independent NAM implementation.

#include <armadillo>
#include <cstddef>
#include <string>
#include <vector>

namespace nam
{

struct WeightedLinearRegressionResult
{
  bool ok{false};
  double intercept{0.0};  // estimate at tau = 0
  double slope{0.0};
  double residual_rms{0.0};  // sqrt(sum w e^2 / sum w)
  double temporal_denom{0.0};  // sum w (tau - tau_bar)^2
  std::size_t n_used{0};
  std::string reject_reason;
};

struct WeightedVector2RegressionResult
{
  bool ok{false};
  arma::vec::fixed<2> intercept;
  arma::vec::fixed<2> slope;
  double residual_rms{0.0};
  double temporal_denom{0.0};
  std::size_t n_used{0};
  std::string reject_reason;

  WeightedVector2RegressionResult()
  {
    intercept.zeros();
    slope.zeros();
  }
};

struct WeightedVector3RegressionResult
{
  bool ok{false};
  arma::vec::fixed<3> intercept;
  arma::vec::fixed<3> slope;
  double residual_rms{0.0};  // weighted RMS of ||e_i||
  double temporal_denom{0.0};
  std::size_t n_used{0};
  std::string reject_reason;

  WeightedVector3RegressionResult()
  {
    intercept.zeros();
    slope.zeros();
  }
};

// Scalar WLS. times / values / weights same length.
WeightedLinearRegressionResult weighted_linear_regression_at_zero(
  const std::vector<double> & tau,
  const std::vector<double> & values,
  const std::vector<double> & weights);

// Shared design matrix (same tau, weights) for two coordinates.
WeightedVector2RegressionResult weighted_linear_regression_vec2_at_zero(
  const std::vector<double> & tau,
  const std::vector<arma::vec::fixed<2>> & values,
  const std::vector<double> & weights);

// Shared design matrix (same tau, weights) for three coordinates.
WeightedVector3RegressionResult weighted_linear_regression_vec3_at_zero(
  const std::vector<double> & tau,
  const std::vector<arma::vec::fixed<3>> & values,
  const std::vector<double> & weights);

// Recency weight for causal samples: w = exp(tau / W) with tau <= 0, W > 0.
// Equivalently exp(-(t0 - t) / W). Returns 0 for nonfinite / nonpositive W or
// for tau > 0 (noncausal).
double exp_recency_weight(double tau_s, double window_s);

}  // namespace nam

#endif  // NAM_WEIGHTED_LINEAR_REGRESSION_HPP
