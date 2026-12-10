#ifndef LOCALSLAM_WEIGHTED_LINEAR_REGRESSION_HPP_
#define LOCALSLAM_WEIGHTED_LINEAR_REGRESSION_HPP_

/**
 * A2 — Generic weighted causal local linear regression at epoch t0:
 *   y_i = y0 + slope * (t_i - t0) + ε_i
 * Reusable for attitude (A2) and external XY origin (A3).
 */

#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

namespace localslam
{

struct WeightedLinearRegressionResult
{
  bool ok{false};
  double intercept{0.0};  // estimate at t0
  double slope{0.0};
  double residual_rms{0.0};
  std::size_t n_used{0};
  std::string reject_reason;
};

/**
 * Weighted least squares for intercept/slope at t0.
 * times_s / values / weights must be same length; only finite samples with
 * weight > 0 and t_i <= t0 + eps are used (causal).
 */
inline WeightedLinearRegressionResult weighted_linear_regression_at_t0(
  const std::vector<double> & times_s,
  const std::vector<double> & values,
  const std::vector<double> & weights,
  double t0_s,
  double causal_eps_s = 1e-9)
{
  WeightedLinearRegressionResult out;
  if (times_s.size() != values.size() || times_s.size() != weights.size()) {
    out.reject_reason = "size_mismatch";
    return out;
  }
  // Normal equations for [y0, slope]:
  //   Σw    Σw·τ     | y0    = Σw·y
  //   Σw·τ  Σw·τ²    | slope   Σw·τ·y
  double sw = 0.0;
  double sw_tau = 0.0;
  double sw_tau2 = 0.0;
  double sw_y = 0.0;
  double sw_tau_y = 0.0;
  std::size_t n = 0;
  for (std::size_t i = 0; i < times_s.size(); ++i) {
    const double t = times_s[i];
    const double y = values[i];
    const double w = weights[i];
    if (!std::isfinite(t) || !std::isfinite(y) || !std::isfinite(w) || w <= 0.0) {
      continue;
    }
    if (t > t0_s + causal_eps_s) {
      continue;
    }
    const double tau = t - t0_s;
    sw += w;
    sw_tau += w * tau;
    sw_tau2 += w * tau * tau;
    sw_y += w * y;
    sw_tau_y += w * tau * y;
    ++n;
  }
  out.n_used = n;
  if (n < 2) {
    out.reject_reason = "insufficient_samples";
    return out;
  }
  const double det = sw * sw_tau2 - sw_tau * sw_tau;
  if (!std::isfinite(det) || std::abs(det) < 1e-18 * std::max(1.0, sw * sw_tau2)) {
    // Degenerate (e.g. all times equal): fall back to weighted mean intercept.
    if (sw <= 0.0) {
      out.reject_reason = "degenerate_weights";
      return out;
    }
    out.intercept = sw_y / sw;
    out.slope = 0.0;
    out.ok = true;
    out.reject_reason.clear();
  } else {
    out.intercept = (sw_tau2 * sw_y - sw_tau * sw_tau_y) / det;
    out.slope = (-sw_tau * sw_y + sw * sw_tau_y) / det;
    if (!std::isfinite(out.intercept) || !std::isfinite(out.slope)) {
      out.reject_reason = "non_finite_solution";
      out.ok = false;
      return out;
    }
    out.ok = true;
  }

  double sse = 0.0;
  double wsum = 0.0;
  for (std::size_t i = 0; i < times_s.size(); ++i) {
    const double t = times_s[i];
    const double y = values[i];
    const double w = weights[i];
    if (!std::isfinite(t) || !std::isfinite(y) || !std::isfinite(w) || w <= 0.0) {
      continue;
    }
    if (t > t0_s + causal_eps_s) {
      continue;
    }
    const double pred = out.intercept + out.slope * (t - t0_s);
    const double e = y - pred;
    sse += w * e * e;
    wsum += w;
  }
  out.residual_rms = (wsum > 0.0) ? std::sqrt(sse / wsum) : 0.0;
  return out;
}

/** Recency weight: w = exp(-(t0-t)/tau), clipped. */
inline double exp_recency_weight(double t_s, double t0_s, double tau_s)
{
  if (!(tau_s > 0.0) || !std::isfinite(tau_s)) {
    return 1.0;
  }
  const double age = t0_s - t_s;
  if (age < 0.0) {
    return 0.0;
  }
  return std::exp(-age / tau_s);
}

}  // namespace localslam

#endif  // LOCALSLAM_WEIGHTED_LINEAR_REGRESSION_HPP_