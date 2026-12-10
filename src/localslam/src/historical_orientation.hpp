#ifndef LOCALSLAM_HISTORICAL_ORIENTATION_HPP_
#define LOCALSLAM_HISTORICAL_ORIENTATION_HPP_

/**
 * A2 — Causal complete orientation at t0 from attitude history.
 */

#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

#include "attitude_history_buffer.hpp"
#include "weighted_linear_regression.hpp"

namespace localslam
{

struct HistoricalOrientationConfig
{
  double window_s{1.0};
  std::size_t min_samples{10};
  double max_latest_age_s{0.1};
  double min_coverage_s{0.5};
  double outlier_k_sigma{4.0};  // residual gate vs first-pass rms
};

struct HistoricalOrientationResult
{
  bool ok{false};
  bool used_regression{false};
  bool used_fallback_single{false};
  double roll{0.0};
  double pitch{0.0};
  double yaw{0.0};
  int64_t t0_ns{0};
  std::size_t n_samples{0};
  double coverage_s{0.0};
  double latest_age_s{0.0};
  std::string reject_reason;
  std::string detail;
};

inline constexpr double kPi = 3.14159265358979323846;

inline void unwrap_angles_inplace(std::vector<double> & a)
{
  for (std::size_t i = 1; i < a.size(); ++i) {
    double d = a[i] - a[i - 1];
    while (d > kPi) {
      a[i] -= 2.0 * kPi;
      d -= 2.0 * kPi;
    }
    while (d < -kPi) {
      a[i] += 2.0 * kPi;
      d += 2.0 * kPi;
    }
  }
}

inline void wrap_to_pi(double & a)
{
  while (a > kPi) {
    a -= 2.0 * kPi;
  }
  while (a < -kPi) {
    a += 2.0 * kPi;
  }
}

/**
 * Estimate orientation at t0_ns using only samples with time_ns <= t0_ns.
 * If now_ns > 0, enforce max_latest_age against now_ns - t0 (or latest).
 */
inline HistoricalOrientationResult estimate_orientation_at_t0(
  const std::vector<AttitudeHistorySample> & samples,
  int64_t t0_ns,
  const HistoricalOrientationConfig & cfg,
  int64_t now_ns = 0)
{
  HistoricalOrientationResult out;
  out.t0_ns = t0_ns;
  if (t0_ns <= 0) {
    out.reject_reason = "invalid_t0";
    return out;
  }
  const double t0_s = static_cast<double>(t0_ns) * 1e-9;
  const double window = cfg.window_s > 0.0 ? cfg.window_s : 1.0;
  const int64_t window_ns = static_cast<int64_t>(window * 1e9);

  std::vector<AttitudeHistorySample> causal;
  causal.reserve(samples.size());
  for (const auto & s : samples) {
    if (s.time_ns > t0_ns) {
      continue;
    }
    if (s.time_ns < t0_ns - window_ns) {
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

  auto single_fallback = [&](const char * reason) {
    out.ok = true;
    out.used_fallback_single = true;
    out.used_regression = false;
    out.roll = causal.back().roll;
    out.pitch = causal.back().pitch;
    out.yaw = causal.back().yaw;
    wrap_to_pi(out.yaw);
    out.reject_reason.clear();
    out.detail = reason;
    out.t0_ns = causal.back().time_ns;
  };

  if (causal.size() < cfg.min_samples || out.coverage_s < cfg.min_coverage_s ||
      out.latest_age_s > cfg.max_latest_age_s)
  {
    // Prefer single-sample fallback when at least one fresh sample exists.
    if (out.latest_age_s <= cfg.max_latest_age_s) {
      single_fallback("insufficient_history_fallback_single");
      return out;
    }
    out.reject_reason = "stale_or_insufficient_history";
    return out;
  }

  std::vector<double> times;
  std::vector<double> rolls;
  std::vector<double> pitches;
  std::vector<double> yaws;
  std::vector<double> weights;
  times.reserve(causal.size());
  for (const auto & s : causal) {
    times.push_back(static_cast<double>(s.time_ns) * 1e-9);
    rolls.push_back(s.roll);
    pitches.push_back(s.pitch);
    yaws.push_back(s.yaw);
    weights.push_back(exp_recency_weight(times.back(), t0_s, window));
  }
  unwrap_angles_inplace(yaws);
  // Mild unwrap for roll (optional continuity).
  unwrap_angles_inplace(rolls);

  auto regress_axis = [&](std::vector<double> vals, const char * name) {
    // First pass
    auto r1 = weighted_linear_regression_at_t0(times, vals, weights, t0_s);
    if (!r1.ok) {
      return r1;
    }
    // Simple outlier down-weight: second pass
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

  const auto rr = regress_axis(rolls, "roll");
  const auto rp = regress_axis(pitches, "pitch");
  const auto ry = regress_axis(yaws, "yaw");
  if (!rr.ok || !rp.ok || !ry.ok) {
    single_fallback("regression_failed_fallback_single");
    return out;
  }

  out.ok = true;
  out.used_regression = true;
  out.roll = rr.intercept;
  out.pitch = rp.intercept;
  out.yaw = ry.intercept;
  wrap_to_pi(out.yaw);
  wrap_to_pi(out.roll);
  return out;
}

}  // namespace localslam

#endif  // LOCALSLAM_HISTORICAL_ORIENTATION_HPP_