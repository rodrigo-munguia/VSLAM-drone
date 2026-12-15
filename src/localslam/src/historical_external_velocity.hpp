#ifndef LOCALSLAM_HISTORICAL_EXTERNAL_VELOCITY_HPP_
#define LOCALSLAM_HISTORICAL_EXTERNAL_VELOCITY_HPP_

#include <array>
#include <algorithm>
#include <map>
#include "external_xy_history_buffer.hpp"
#include "weighted_linear_regression.hpp"

namespace localslam
{

struct HistoricalExternalVelocity
{
  static constexpr double window_s = 3.0;
  static constexpr double min_span_s = 1.0;
  std::array<double, 2> enu{};
  std::array<double, 2> residual_rms{};
  std::array<double, 2> slope_std{};
  std::size_t count{0};
  int64_t oldest_ns{0}, newest_ns{0};
  double span_s{0.0}, age_s{0.0};
  const char * fallback{"no_causal_samples"};
};

inline HistoricalExternalVelocity estimate_external_velocity(
  const std::vector<ExternalXyHistorySample> & samples, int64_t epoch_ns,
  std::size_t min_samples, double max_age_s)
{
  HistoricalExternalVelocity result;
  constexpr int64_t window_ns = HistoricalExternalVelocity::window_s * 1e9;
  std::map<int64_t, std::array<double, 2>> valid;
  for (const auto & sample : samples) {
    if (sample.time_ns > 0 && sample.time_ns <= epoch_ns &&
        epoch_ns - sample.time_ns <= window_ns &&
        std::isfinite(sample.x_n) && std::isfinite(sample.y_n)) {
      valid[sample.time_ns] = {sample.x_n, sample.y_n};
    }
  }
  result.count = valid.size();
  if (valid.empty()) {
    return result;
  }
  result.oldest_ns = valid.begin()->first;
  result.newest_ns = valid.rbegin()->first;
  result.span_s = (result.newest_ns - result.oldest_ns) * 1e-9;
  result.age_s = (epoch_ns - result.newest_ns) * 1e-9;
  if (result.age_s > max_age_s) {
    result.fallback = "stale_history";
    return result;
  }
  if (result.count < std::max<std::size_t>(3, min_samples) ||
      result.span_s < HistoricalExternalVelocity::min_span_s) {
    result.fallback = "insufficient_history";
    return result;
  }

  std::vector<double> times;
  std::array<std::vector<double>, 2> positions;
  double mean_time = 0.0;
  const auto origin = valid.begin()->second;
  for (const auto & [time, xy] : valid) {
    times.push_back((time - epoch_ns) * 1e-9);
    mean_time += times.back() / result.count;
    positions[0].push_back(xy[0] - origin[0]);
    positions[1].push_back(xy[1] - origin[1]);
  }
  double spread = 0.0;
  for (const auto time : times) {
    spread += (time - mean_time) * (time - mean_time);
  }
  const std::vector<double> weights(result.count, 1.0);
  std::array<double, 2> slope{};
  for (std::size_t axis = 0; axis < slope.size(); ++axis) {
    const auto fit = weighted_linear_regression_at_t0(times, positions[axis], weights, 0.0);
    if (!fit.ok || !std::isfinite(fit.residual_rms) || !(spread > 0.0)) {
      result.fallback = "regression_failed";
      return result;
    }
    slope[axis] = fit.slope;
    result.residual_rms[axis] = fit.residual_rms;
    result.slope_std[axis] = fit.residual_rms *
      std::sqrt(result.count / ((result.count - 2) * spread));
  }
  result.enu = slope;
  result.fallback = nullptr;
  return result;
}

}  // namespace localslam

#endif
