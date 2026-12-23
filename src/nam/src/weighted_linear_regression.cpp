#include "weighted_linear_regression.hpp"

#include <array>
#include <cmath>

namespace nam
{

double exp_recency_weight(double tau_s, double window_s)
{
  if (!(window_s > 0.0) || !std::isfinite(window_s) || !std::isfinite(tau_s)) {
    return 0.0;
  }
  if (tau_s > 0.0) {
    return 0.0;
  }
  return std::exp(tau_s / window_s);
}

WeightedLinearRegressionResult weighted_linear_regression_at_zero(
  const std::vector<double> & tau,
  const std::vector<double> & values,
  const std::vector<double> & weights)
{
  WeightedLinearRegressionResult out;
  if (tau.size() != values.size() || tau.size() != weights.size()) {
    out.reject_reason = "size_mismatch";
    return out;
  }

  double sw = 0.0;
  double sw_tau = 0.0;
  double sw_y = 0.0;
  std::size_t n = 0;
  for (std::size_t i = 0; i < tau.size(); ++i) {
    const double t = tau[i];
    const double y = values[i];
    const double w = weights[i];
    if (!std::isfinite(t) || !std::isfinite(y) || !std::isfinite(w) || !(w > 0.0)) {
      continue;
    }
    sw += w;
    sw_tau += w * t;
    sw_y += w * y;
    ++n;
  }
  out.n_used = n;
  if (n < 2 || !(sw > 0.0)) {
    out.reject_reason = "insufficient_samples";
    return out;
  }

  const double tau_bar = sw_tau / sw;
  const double y_bar = sw_y / sw;

  double denom = 0.0;
  double numer = 0.0;
  for (std::size_t i = 0; i < tau.size(); ++i) {
    const double t = tau[i];
    const double y = values[i];
    const double w = weights[i];
    if (!std::isfinite(t) || !std::isfinite(y) || !std::isfinite(w) || !(w > 0.0)) {
      continue;
    }
    const double dt = t - tau_bar;
    denom += w * dt * dt;
    numer += w * dt * (y - y_bar);
  }
  out.temporal_denom = denom;

  constexpr double kDenomFloor = 1e-18;
  if (!(denom > kDenomFloor * std::max(1.0, sw))) {
    // Degenerate timestamps: intercept = weighted mean, slope = 0.
    out.intercept = y_bar;
    out.slope = 0.0;
    out.ok = true;
    // Still report residual vs constant model; caller may reject separately.
  } else {
    out.slope = numer / denom;
    out.intercept = y_bar - out.slope * tau_bar;
    if (!std::isfinite(out.intercept) || !std::isfinite(out.slope)) {
      out.reject_reason = "non_finite_solution";
      out.ok = false;
      return out;
    }
    out.ok = true;
  }

  double sse = 0.0;
  double wsum = 0.0;
  for (std::size_t i = 0; i < tau.size(); ++i) {
    const double t = tau[i];
    const double y = values[i];
    const double w = weights[i];
    if (!std::isfinite(t) || !std::isfinite(y) || !std::isfinite(w) || !(w > 0.0)) {
      continue;
    }
    const double e = y - (out.intercept + out.slope * t);
    sse += w * e * e;
    wsum += w;
  }
  out.residual_rms = (wsum > 0.0) ? std::sqrt(sse / wsum) : 0.0;
  return out;
}

WeightedVector2RegressionResult weighted_linear_regression_vec2_at_zero(
  const std::vector<double> & tau,
  const std::vector<arma::vec::fixed<2>> & values,
  const std::vector<double> & weights)
{
  WeightedVector2RegressionResult out;
  if (tau.size() != values.size() || tau.size() != weights.size()) {
    out.reject_reason = "size_mismatch";
    return out;
  }

  std::array<std::vector<double>, 2> cols;
  for (int a = 0; a < 2; ++a) {
    cols[a].resize(values.size());
  }
  for (std::size_t i = 0; i < values.size(); ++i) {
    for (int a = 0; a < 2; ++a) {
      cols[a][i] = values[i](a);
    }
  }

  WeightedLinearRegressionResult axis[2];
  for (int a = 0; a < 2; ++a) {
    axis[a] = weighted_linear_regression_at_zero(tau, cols[a], weights);
    if (!axis[a].ok) {
      out.reject_reason = axis[a].reject_reason.empty()
        ? "axis_failed"
        : axis[a].reject_reason;
      return out;
    }
    out.intercept(a) = axis[a].intercept;
    out.slope(a) = axis[a].slope;
  }
  out.n_used = axis[0].n_used;
  out.temporal_denom = axis[0].temporal_denom;
  if (!(out.temporal_denom > 1e-18 * std::max(1.0, static_cast<double>(out.n_used)))) {
    out.reject_reason = "degenerate_timestamps";
    out.ok = false;
    return out;
  }

  double sse = 0.0;
  double wsum = 0.0;
  for (std::size_t i = 0; i < tau.size(); ++i) {
    const double t = tau[i];
    const double w = weights[i];
    if (!std::isfinite(t) || !std::isfinite(w) || !(w > 0.0)) {
      continue;
    }
    if (!arma::is_finite(values[i])) {
      continue;
    }
    const arma::vec::fixed<2> pred = out.intercept + out.slope * t;
    const arma::vec::fixed<2> e = values[i] - pred;
    sse += w * arma::dot(e, e);
    wsum += w;
  }
  out.residual_rms = (wsum > 0.0) ? std::sqrt(sse / wsum) : 0.0;
  out.ok = true;
  return out;
}

WeightedVector3RegressionResult weighted_linear_regression_vec3_at_zero(
  const std::vector<double> & tau,
  const std::vector<arma::vec::fixed<3>> & values,
  const std::vector<double> & weights)
{
  WeightedVector3RegressionResult out;
  if (tau.size() != values.size() || tau.size() != weights.size()) {
    out.reject_reason = "size_mismatch";
    return out;
  }

  std::array<std::vector<double>, 3> cols;
  for (int a = 0; a < 3; ++a) {
    cols[a].resize(values.size());
  }
  for (std::size_t i = 0; i < values.size(); ++i) {
    for (int a = 0; a < 3; ++a) {
      cols[a][i] = values[i](a);
    }
  }

  WeightedLinearRegressionResult axis[3];
  for (int a = 0; a < 3; ++a) {
    axis[a] = weighted_linear_regression_at_zero(tau, cols[a], weights);
    if (!axis[a].ok) {
      out.reject_reason = axis[a].reject_reason.empty()
        ? "axis_failed"
        : axis[a].reject_reason;
      return out;
    }
    out.intercept(a) = axis[a].intercept;
    out.slope(a) = axis[a].slope;
  }
  out.n_used = axis[0].n_used;
  out.temporal_denom = axis[0].temporal_denom;
  // Shared design: require the same temporal denom across axes.
  if (!(out.temporal_denom > 1e-18 * std::max(1.0, static_cast<double>(out.n_used)))) {
    // Degenerate: keep intercepts (means) but mark failure for slope use.
    out.reject_reason = "degenerate_timestamps";
    out.ok = false;
    return out;
  }

  double sse = 0.0;
  double wsum = 0.0;
  for (std::size_t i = 0; i < tau.size(); ++i) {
    const double t = tau[i];
    const double w = weights[i];
    if (!std::isfinite(t) || !std::isfinite(w) || !(w > 0.0)) {
      continue;
    }
    if (!arma::is_finite(values[i])) {
      continue;
    }
    const arma::vec::fixed<3> pred = out.intercept + out.slope * t;
    const arma::vec::fixed<3> e = values[i] - pred;
    sse += w * arma::dot(e, e);
    wsum += w;
  }
  out.residual_rms = (wsum > 0.0) ? std::sqrt(sse / wsum) : 0.0;
  out.ok = true;
  return out;
}

}  // namespace nam
