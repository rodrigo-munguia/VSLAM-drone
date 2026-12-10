#ifndef LOCALSLAM_HISTORICAL_EXTERNAL_XY_HPP_
#define LOCALSLAM_HISTORICAL_EXTERNAL_XY_HPP_

/**
 * A3 — Causal external XY origin (p_ref^N) at initialization epoch t0.
 * Reuses weighted_linear_regression_at_t0; slope used only for origin at t0
 * (no velocity state / velocity measurement).
 */

#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

#include "external_xy_history_buffer.hpp"
#include "weighted_linear_regression.hpp"

namespace localslam
{

struct HistoricalExternalXyConfig
{
  double window_s{2.0};
  std::size_t min_samples{5};
  double max_latest_age_s{0.3};
  double min_coverage_s{0.5};
  /** Single-sample fallback: |t_sample - t0| must be <= this. */
  double single_sample_max_dt_s{0.3};
  double outlier_k_sigma{4.0};
};

struct HistoricalExternalXyResult
{
  bool ok{false};
  bool used_regression{false};
  bool used_fallback_single{false};
  double ref_n_x{0.0};
  double ref_n_y{0.0};
  int64_t t0_ns{0};
  std::size_t n_samples{0};
  double coverage_s{0.0};
  double latest_age_s{0.0};
  std::string reject_reason;
  std::string detail;
};

/**
 * Estimate p_ref^N at t0_ns using only samples with time_ns <= t0_ns.
 * Normal policy pairs with p_ref^L = (0,0) at C1 init.
 */
inline HistoricalExternalXyResult estimate_external_xy_origin_at_t0(
  const std::vector<ExternalXyHistorySample> & samples,
  int64_t t0_ns,
  const HistoricalExternalXyConfig & cfg,
  int64_t now_ns = 0)
{
  HistoricalExternalXyResult out;
  out.t0_ns = t0_ns;
  if (t0_ns <= 0) {
    out.reject_reason = "invalid_t0";
    return out;
  }
  const double t0_s = static_cast<double>(t0_ns) * 1e-9;
  const double window = cfg.window_s > 0.0 ? cfg.window_s : 2.0;
  const int64_t window_ns = static_cast<int64_t>(window * 1e9);

  std::vector<ExternalXyHistorySample> causal;
  causal.reserve(samples.size());
  for (const auto & s : samples) {
    if (s.time_ns > t0_ns) {
      continue;
    }
    if (s.time_ns < t0_ns - window_ns) {
      continue;
    }
    if (!std::isfinite(s.x_n) || !std::isfinite(s.y_n)) {
      continue;
    }
    causal.push_back(s);
  }
  out.n_samples = causal.size();
  if (causal.empty()) {
    out.reject_reason = "no_causal_samples";
    return out;
  }

  const int64_t oldest = causal.front().time_ns;
  const int64_t newest = causal.back().time_ns;
  out.coverage_s = static_cast<double>(newest - oldest) * 1e-9;
  const int64_t age_ref = (now_ns > 0) ? now_ns : t0_ns;
  out.latest_age_s = static_cast<double>(age_ref - newest) * 1e-9;
  if (out.latest_age_s < 0.0) {
    out.latest_age_s = 0.0;
  }

  auto single_fallback = [&](const char * reason) -> bool {
    const auto & s = causal.back();
    const double dt =
      std::abs(static_cast<double>(s.time_ns - t0_ns) * 1e-9);
    if (dt > cfg.single_sample_max_dt_s) {
      return false;
    }
    out.ok = true;
    out.used_fallback_single = true;
    out.used_regression = false;
    out.ref_n_x = s.x_n;
    out.ref_n_y = s.y_n;
    out.reject_reason.clear();
    out.detail = reason;
    out.t0_ns = s.time_ns;
    return true;
  };

  if (causal.size() < cfg.min_samples || out.coverage_s < cfg.min_coverage_s ||
      out.latest_age_s > cfg.max_latest_age_s)
  {
    if (out.latest_age_s <= cfg.max_latest_age_s &&
        single_fallback("insufficient_history_fallback_single"))
    {
      return out;
    }
    out.reject_reason = "stale_or_insufficient_history";
    return out;
  }

  std::vector<double> times;
  std::vector<double> xs;
  std::vector<double> ys;
  std::vector<double> weights;
  times.reserve(causal.size());
  for (const auto & s : causal) {
    times.push_back(static_cast<double>(s.time_ns) * 1e-9);
    xs.push_back(s.x_n);
    ys.push_back(s.y_n);
    weights.push_back(exp_recency_weight(times.back(), t0_s, window));
  }

  auto regress_axis = [&](std::vector<double> vals, const char * name) {
    auto r1 = weighted_linear_regression_at_t0(times, vals, weights, t0_s);
    if (!r1.ok) {
      return r1;
    }
    if (r1.residual_rms > 1e-9 && cfg.outlier_k_sigma > 0.0) {
      std::vector<double> w2 = weights;
      const double thr = cfg.outlier_k_sigma * r1.residual_rms;
      for (std::size_t i = 0; i < vals.size(); ++i) {
        const double pred = r1.intercept + r1.slope * (times[i] - t0_s);
        if (std::abs(vals[i] - pred) > thr) {
          w2[i] *= 0.05;
        }
      }
      auto r2 = weighted_linear_regression_at_t0(times, vals, w2, t0_s);
      if (r2.ok) {
        r2.reject_reason = std::string(name) + "_reweighted";
        return r2;
      }
    }
    return r1;
  };

  const auto rx = regress_axis(xs, "x");
  const auto ry = regress_axis(ys, "y");
  if (!rx.ok || !ry.ok) {
    if (single_fallback("regression_failed_fallback_single")) {
      return out;
    }
    out.reject_reason = "regression_failed";
    out.detail = (rx.ok ? ry.reject_reason : rx.reject_reason);
    return out;
  }

  out.ok = true;
  out.used_regression = true;
  out.used_fallback_single = false;
  out.ref_n_x = rx.intercept;
  out.ref_n_y = ry.intercept;
  out.reject_reason.clear();
  out.detail = "regression";
  return out;
}

/**
 * Delayed-origin registration at first suitable sample t1 (no EKF update).
 * Caller supplies synchronized internal position at the measurement epoch.
 * Translation error accumulated before t1 is not recoverable by this fallback.
 */
struct DelayedExternalXyOrigin
{
  bool ok{false};
  double ref_n_x{0.0};
  double ref_n_y{0.0};
  double ref_l_x{0.0};
  double ref_l_y{0.0};
  int64_t t1_ns{0};
  std::string reject_reason;
};

inline DelayedExternalXyOrigin make_delayed_external_xy_origin(
  double x_n, double y_n,
  double x_l_at_t1, double y_l_at_t1,
  int64_t t1_ns)
{
  DelayedExternalXyOrigin out;
  out.t1_ns = t1_ns;
  if (t1_ns <= 0 || !std::isfinite(x_n) || !std::isfinite(y_n) ||
      !std::isfinite(x_l_at_t1) || !std::isfinite(y_l_at_t1))
  {
    out.reject_reason = "invalid_delayed_sample";
    return out;
  }
  out.ok = true;
  out.ref_n_x = x_n;
  out.ref_n_y = y_n;
  out.ref_l_x = x_l_at_t1;
  out.ref_l_y = y_l_at_t1;
  return out;
}

}  // namespace localslam

#endif  // LOCALSLAM_HISTORICAL_EXTERNAL_XY_HPP_
