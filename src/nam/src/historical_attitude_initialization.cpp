#include "historical_attitude_initialization.hpp"

#include "quaternion_math.hpp"
#include "weighted_linear_regression.hpp"

#include <cmath>
#include <limits>

namespace nam
{

namespace
{

constexpr double kPiBound = 3.14159265358979323846;

HistoricalAttitudeResult make_fail(
  HistoricalAttitudeStatus st, Timestamp t0, std::size_t n_supplied)
{
  HistoricalAttitudeResult r;
  r.status = st;
  r.t0 = t0;
  r.n_supplied = n_supplied;
  return r;
}

}  // namespace

bool HistoricalAttitudeConfig::is_valid() const
{
  if (!std::isfinite(window_s) || !(window_s > 0.0)) {
    return false;
  }
  if (min_samples < 2) {
    return false;
  }
  if (!std::isfinite(min_span_s) || !(min_span_s > 0.0)) {
    return false;
  }
  if (min_span_s > window_s) {
    return false;
  }
  if (!std::isfinite(max_age_s) || max_age_s < 0.0) {
    return false;
  }
  if (max_age_s > window_s) {
    return false;
  }
  if (!std::isfinite(max_relative_rotation_rad) ||
      !(max_relative_rotation_rad > 0.0) ||
      !(max_relative_rotation_rad < kPiBound))
  {
    return false;
  }
  const double ns = window_s * 1.0e9;
  if (!(ns <= static_cast<double>(kTimestampMax))) {
    return false;
  }
  return true;
}

HistoricalAttitudeResult estimate_historical_attitude(
  const std::vector<TimestampedAttitude> & observations,
  Timestamp t0,
  const HistoricalAttitudeConfig & config)
{
  const std::size_t n_supplied = observations.size();
  if (!config.is_valid() || !timestamp_in_domain(t0)) {
    return make_fail(HistoricalAttitudeStatus::InvalidInput, t0, n_supplied);
  }

  // Chronological + distinct timestamps.
  for (std::size_t i = 0; i < observations.size(); ++i) {
    const Timestamp ti = observations[i].stamp;
    if (!timestamp_in_domain(ti)) {
      return make_fail(HistoricalAttitudeStatus::InvalidInput, t0, n_supplied);
    }
    if (i > 0) {
      if (ti < observations[i - 1].stamp) {
        return make_fail(
          HistoricalAttitudeStatus::Nonchronological, t0, n_supplied);
      }
      if (ti == observations[i - 1].stamp) {
        return make_fail(
          HistoricalAttitudeStatus::DuplicateTimestamps, t0, n_supplied);
      }
    }
  }

  const Timestamp window_ns =
    static_cast<Timestamp>(std::llround(config.window_s * 1.0e9));
  Timestamp window_start = kTimestampMin;
  if (t0 >= kTimestampMin + window_ns) {
    window_start = t0 - window_ns;
  }

  std::vector<std::size_t> eligible;
  eligible.reserve(observations.size());
  std::size_t n_excluded = 0;
  for (std::size_t i = 0; i < observations.size(); ++i) {
    const Timestamp ti = observations[i].stamp;
    if (ti > t0 || ti < window_start) {
      ++n_excluded;
      continue;
    }
    eligible.push_back(i);
  }

  HistoricalAttitudeResult early;
  early.t0 = t0;
  early.n_supplied = n_supplied;
  early.n_excluded_window = n_excluded;

  if (eligible.empty()) {
    early.status = HistoricalAttitudeStatus::InsufficientSamples;
    return early;
  }

  // Newest eligible = last in chronological eligible set.
  const std::size_t newest_idx = eligible.back();
  arma::vec::fixed<4> q_ref;
  if (!quat_normalize(observations[newest_idx].q_WB, q_ref)) {
    early.status = HistoricalAttitudeStatus::InvalidInput;
    return early;
  }
  const Timestamp q_ref_stamp = observations[newest_idx].stamp;

  std::vector<double> tau;
  std::vector<arma::vec::fixed<3>> phis;
  std::vector<double> weights;
  tau.reserve(eligible.size());
  phis.reserve(eligible.size());
  weights.reserve(eligible.size());

  double max_rel = 0.0;
  for (std::size_t idx : eligible) {
    const auto & obs = observations[idx];
    arma::vec::fixed<4> q_i;
    if (!quat_normalize(obs.q_WB, q_i)) {
      early.status = HistoricalAttitudeStatus::InvalidInput;
      return early;
    }
    q_i = quat_align_sign(q_i, q_ref);
    const arma::vec::fixed<4> q_rel =
      quat_multiply(quat_conjugate(q_ref), q_i);
    arma::vec::fixed<3> phi;
    if (!quat_log_map(q_rel, phi)) {
      early.status = HistoricalAttitudeStatus::GeometryUnsupported;
      return early;
    }
    const double mag = arma::norm(phi);
    if (!(mag <= config.max_relative_rotation_rad)) {
      early.status = HistoricalAttitudeStatus::GeometryUnsupported;
      early.max_relative_rotation_rad = mag;
      return early;
    }
    max_rel = std::max(max_rel, mag);

    // tau = (t_i - t0) ≤ 0 for causal samples.
    double dt_s = 0.0;
    if (obs.stamp < t0) {
      if (!timestamp_delta_seconds(t0, obs.stamp, dt_s)) {
        early.status = HistoricalAttitudeStatus::InvalidInput;
        return early;
      }
      dt_s = -dt_s;
    } else {
      dt_s = 0.0;  // stamp == t0
    }

    const double w = exp_recency_weight(dt_s, config.window_s);
    if (!(w > 0.0)) {
      early.status = HistoricalAttitudeStatus::NumericalFailure;
      return early;
    }
    tau.push_back(dt_s);
    phis.push_back(phi);
    weights.push_back(w);
  }

  early.n_used = tau.size();
  early.q_ref_stamp = q_ref_stamp;
  early.max_relative_rotation_rad = max_rel;

  const Timestamp oldest = observations[eligible.front()].stamp;
  const Timestamp newest = observations[eligible.back()].stamp;
  double span_s = 0.0;
  if (!timestamp_delta_seconds(newest, oldest, span_s)) {
    early.status = HistoricalAttitudeStatus::InvalidInput;
    return early;
  }
  early.history_span_s = span_s;

  double age_s = 0.0;
  if (!timestamp_delta_seconds(t0, newest, age_s)) {
    early.status = HistoricalAttitudeStatus::InvalidInput;
    return early;
  }
  early.newest_age_s = age_s;

  if (early.n_used < config.min_samples) {
    early.status = HistoricalAttitudeStatus::InsufficientSamples;
    return early;
  }
  if (early.history_span_s < config.min_span_s) {
    early.status = HistoricalAttitudeStatus::InsufficientSpan;
    return early;
  }
  if (early.newest_age_s > config.max_age_s) {
    early.status = HistoricalAttitudeStatus::StaleHistory;
    return early;
  }

  const auto fit =
    weighted_linear_regression_vec3_at_zero(tau, phis, weights);
  if (!fit.ok) {
    early.status = HistoricalAttitudeStatus::NumericalFailure;
    early.temporal_denom = fit.temporal_denom;
    early.residual_rms_rad = fit.residual_rms;
    return early;
  }

  const double phi0_mag = arma::norm(fit.intercept);
  if (!(phi0_mag <= config.max_relative_rotation_rad)) {
    early.status = HistoricalAttitudeStatus::GeometryUnsupported;
    early.phi0 = fit.intercept;
    early.slope_rad_s = fit.slope;
    early.max_relative_rotation_rad =
      std::max(max_rel, phi0_mag);
    return early;
  }

  arma::vec::fixed<4> dq;
  if (!quat_exp_map(fit.intercept, dq)) {
    early.status = HistoricalAttitudeStatus::NumericalFailure;
    return early;
  }
  arma::vec::fixed<4> q_init;
  if (!quat_normalize(quat_multiply(q_ref, dq), q_init)) {
    early.status = HistoricalAttitudeStatus::NumericalFailure;
    return early;
  }

  early.status = HistoricalAttitudeStatus::Ok;
  early.q_initial = q_init;
  early.phi0 = fit.intercept;
  early.slope_rad_s = fit.slope;
  early.residual_rms_rad = fit.residual_rms;
  early.temporal_denom = fit.temporal_denom;
  return early;
}

}  // namespace nam
