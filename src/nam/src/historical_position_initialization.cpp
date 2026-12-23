#include "historical_position_initialization.hpp"

#include "weighted_linear_regression.hpp"

#include <cmath>
#include <vector>

namespace nam
{

bool HistoricalPositionConfig::is_valid() const
{
  if (!std::isfinite(window_s) || !(window_s > 0.0)) {
    return false;
  }
  if (min_samples < 2) {
    return false;
  }
  if (!std::isfinite(min_span_s) || !(min_span_s > 0.0) || min_span_s > window_s) {
    return false;
  }
  if (!std::isfinite(max_age_s) || max_age_s < 0.0 || max_age_s > window_s) {
    return false;
  }
  const double ns = window_s * 1.0e9;
  if (!(ns <= static_cast<double>(kTimestampMax))) {
    return false;
  }
  return true;
}

bool HistoricalSplitPositionResult::try_assemble_complete(
  HistoricalTranslationEstimate & out) const
{
  if (!complete_ok()) {
    return false;
  }
  HistoricalTranslationEstimate assembled;
  assembled.p_W(0) = horizontal.p_xy(0);
  assembled.p_W(1) = horizontal.p_xy(1);
  assembled.p_W(2) = vertical.altitude;
  assembled.v_W(0) = horizontal.v_xy(0);
  assembled.v_W(1) = horizontal.v_xy(1);
  assembled.v_W(2) = vertical.v_z;
  out = assembled;
  return true;
}

namespace
{

template <typename Obs>
HistoricalPositionStatus check_chronology(
  const std::vector<Obs> & observations)
{
  for (std::size_t i = 0; i < observations.size(); ++i) {
    if (!timestamp_in_domain(observations[i].stamp)) {
      return HistoricalPositionStatus::InvalidInput;
    }
    if (i == 0) {
      continue;
    }
    if (observations[i].stamp < observations[i - 1].stamp) {
      return HistoricalPositionStatus::Nonchronological;
    }
    if (observations[i].stamp == observations[i - 1].stamp) {
      return HistoricalPositionStatus::DuplicateTimestamps;
    }
  }
  return HistoricalPositionStatus::Ok;
}

struct CausalSelection
{
  std::vector<std::size_t> eligible;
  std::size_t n_excluded{0};
  HistoricalPositionStatus status{HistoricalPositionStatus::Ok};
};

template <typename Obs>
CausalSelection select_causal(
  const std::vector<Obs> & observations, Timestamp t0, Timestamp window_ns)
{
  CausalSelection sel;
  Timestamp window_start = kTimestampMin;
  if (t0 >= kTimestampMin + window_ns) {
    window_start = t0 - window_ns;
  }
  for (std::size_t i = 0; i < observations.size(); ++i) {
    const Timestamp ti = observations[i].stamp;
    if (ti > t0 || ti < window_start) {
      ++sel.n_excluded;
      continue;
    }
    sel.eligible.push_back(i);
  }
  if (sel.eligible.empty()) {
    sel.status = HistoricalPositionStatus::InsufficientSamples;
  }
  return sel;
}

struct TimingDiagnostics
{
  double span_s{0.0};
  double age_s{0.0};
  HistoricalPositionStatus status{HistoricalPositionStatus::Ok};
};

TimingDiagnostics timing_from_eligible(
  Timestamp oldest, Timestamp newest, Timestamp t0,
  const HistoricalPositionConfig & config, std::size_t n_used)
{
  TimingDiagnostics d;
  if (!timestamp_delta_seconds(newest, oldest, d.span_s) ||
      !timestamp_delta_seconds(t0, newest, d.age_s))
  {
    d.status = HistoricalPositionStatus::InvalidInput;
    return d;
  }
  if (n_used < config.min_samples) {
    d.status = HistoricalPositionStatus::InsufficientSamples;
    return d;
  }
  if (d.span_s < config.min_span_s) {
    d.status = HistoricalPositionStatus::InsufficientSpan;
    return d;
  }
  if (d.age_s > config.max_age_s) {
    d.status = HistoricalPositionStatus::StaleHistory;
    return d;
  }
  return d;
}

double tau_seconds(Timestamp stamp, Timestamp t0, bool & ok)
{
  ok = true;
  if (stamp == t0) {
    return 0.0;
  }
  if (stamp > t0) {
    ok = false;
    return 0.0;
  }
  double dt = 0.0;
  if (!timestamp_delta_seconds(t0, stamp, dt)) {
    ok = false;
    return 0.0;
  }
  return -dt;
}

}  // namespace

HistoricalPositionXyzResult estimate_historical_position_xyz(
  const std::vector<TimestampedPositionXyz> & observations,
  Timestamp t0,
  const HistoricalPositionConfig & config)
{
  HistoricalPositionXyzResult out;
  out.t0 = t0;
  out.n_supplied = observations.size();

  if (!config.is_valid() || !timestamp_in_domain(t0)) {
    out.status = HistoricalPositionStatus::InvalidInput;
    return out;
  }
  const auto chrono = check_chronology(observations);
  if (chrono != HistoricalPositionStatus::Ok) {
    out.status = chrono;
    return out;
  }

  const Timestamp window_ns =
    static_cast<Timestamp>(std::llround(config.window_s * 1.0e9));
  const auto sel = select_causal(observations, t0, window_ns);
  out.n_excluded_window = sel.n_excluded;
  if (sel.status != HistoricalPositionStatus::Ok) {
    out.status = sel.status;
    return out;
  }

  for (std::size_t idx : sel.eligible) {
    if (!arma::is_finite(observations[idx].z_xyz)) {
      out.status = HistoricalPositionStatus::InvalidInput;
      return out;
    }
  }

  const Timestamp oldest = observations[sel.eligible.front()].stamp;
  const Timestamp newest = observations[sel.eligible.back()].stamp;
  const auto timing =
    timing_from_eligible(oldest, newest, t0, config, sel.eligible.size());
  out.n_used = sel.eligible.size();
  out.history_span_s = timing.span_s;
  out.newest_age_s = timing.age_s;
  if (timing.status != HistoricalPositionStatus::Ok) {
    out.status = timing.status;
    return out;
  }

  // Numerical centering at newest sample (world-frame offset only).
  const arma::vec::fixed<3> p_ref = observations[sel.eligible.back()].z_xyz;
  out.used_position_centering = true;

  std::vector<double> tau;
  std::vector<arma::vec::fixed<3>> vals;
  std::vector<double> weights;
  tau.reserve(sel.eligible.size());
  vals.reserve(sel.eligible.size());
  weights.reserve(sel.eligible.size());
  for (std::size_t idx : sel.eligible) {
    bool ok_tau = false;
    const double dt = tau_seconds(observations[idx].stamp, t0, ok_tau);
    if (!ok_tau) {
      out.status = HistoricalPositionStatus::InvalidInput;
      return out;
    }
    tau.push_back(dt);
    vals.push_back(observations[idx].z_xyz - p_ref);
    weights.push_back(1.0);
  }

  const auto fit = weighted_linear_regression_vec3_at_zero(tau, vals, weights);
  if (!fit.ok) {
    out.status = HistoricalPositionStatus::NumericalFailure;
    out.temporal_denom = fit.temporal_denom;
    out.residual_rms_m = fit.residual_rms;
    return out;
  }

  out.status = HistoricalPositionStatus::Ok;
  out.p_W = fit.intercept + p_ref;
  out.v_W = fit.slope;
  out.residual_rms_m = fit.residual_rms;
  out.temporal_denom = fit.temporal_denom;
  return out;
}

HistoricalPositionXyResult estimate_historical_position_xy(
  const std::vector<TimestampedPositionXy> & observations,
  Timestamp t0,
  const HistoricalPositionConfig & config)
{
  HistoricalPositionXyResult out;
  out.t0 = t0;
  out.n_supplied = observations.size();

  if (!config.is_valid() || !timestamp_in_domain(t0)) {
    out.status = HistoricalPositionStatus::InvalidInput;
    return out;
  }
  const auto chrono = check_chronology(observations);
  if (chrono != HistoricalPositionStatus::Ok) {
    out.status = chrono;
    return out;
  }

  const Timestamp window_ns =
    static_cast<Timestamp>(std::llround(config.window_s * 1.0e9));
  const auto sel = select_causal(observations, t0, window_ns);
  out.n_excluded_window = sel.n_excluded;
  if (sel.status != HistoricalPositionStatus::Ok) {
    out.status = sel.status;
    return out;
  }

  for (std::size_t idx : sel.eligible) {
    if (!arma::is_finite(observations[idx].z_xy)) {
      out.status = HistoricalPositionStatus::InvalidInput;
      return out;
    }
  }

  const Timestamp oldest = observations[sel.eligible.front()].stamp;
  const Timestamp newest = observations[sel.eligible.back()].stamp;
  const auto timing =
    timing_from_eligible(oldest, newest, t0, config, sel.eligible.size());
  out.n_used = sel.eligible.size();
  out.history_span_s = timing.span_s;
  out.newest_age_s = timing.age_s;
  if (timing.status != HistoricalPositionStatus::Ok) {
    out.status = timing.status;
    return out;
  }

  const arma::vec::fixed<2> p_ref = observations[sel.eligible.back()].z_xy;
  out.used_position_centering = true;

  std::vector<double> tau;
  std::vector<arma::vec::fixed<2>> vals;
  std::vector<double> weights;
  tau.reserve(sel.eligible.size());
  vals.reserve(sel.eligible.size());
  weights.reserve(sel.eligible.size());
  for (std::size_t idx : sel.eligible) {
    bool ok_tau = false;
    const double dt = tau_seconds(observations[idx].stamp, t0, ok_tau);
    if (!ok_tau) {
      out.status = HistoricalPositionStatus::InvalidInput;
      return out;
    }
    tau.push_back(dt);
    vals.push_back(observations[idx].z_xy - p_ref);
    weights.push_back(1.0);
  }

  const auto fit = weighted_linear_regression_vec2_at_zero(tau, vals, weights);
  if (!fit.ok) {
    out.status = HistoricalPositionStatus::NumericalFailure;
    out.temporal_denom = fit.temporal_denom;
    out.residual_rms_m = fit.residual_rms;
    return out;
  }

  out.status = HistoricalPositionStatus::Ok;
  out.p_xy = fit.intercept + p_ref;
  out.v_xy = fit.slope;
  out.residual_rms_m = fit.residual_rms;
  out.temporal_denom = fit.temporal_denom;
  return out;
}

HistoricalAltitudeResult estimate_historical_altitude(
  const std::vector<TimestampedAltitude> & observations,
  Timestamp t0,
  const HistoricalPositionConfig & config)
{
  HistoricalAltitudeResult out;
  out.t0 = t0;
  out.n_supplied = observations.size();

  if (!config.is_valid() || !timestamp_in_domain(t0)) {
    out.status = HistoricalPositionStatus::InvalidInput;
    return out;
  }
  const auto chrono = check_chronology(observations);
  if (chrono != HistoricalPositionStatus::Ok) {
    out.status = chrono;
    return out;
  }

  const Timestamp window_ns =
    static_cast<Timestamp>(std::llround(config.window_s * 1.0e9));
  const auto sel = select_causal(observations, t0, window_ns);
  out.n_excluded_window = sel.n_excluded;
  if (sel.status != HistoricalPositionStatus::Ok) {
    out.status = sel.status;
    return out;
  }

  for (std::size_t idx : sel.eligible) {
    if (!std::isfinite(observations[idx].altitude)) {
      out.status = HistoricalPositionStatus::InvalidInput;
      return out;
    }
  }

  const Timestamp oldest = observations[sel.eligible.front()].stamp;
  const Timestamp newest = observations[sel.eligible.back()].stamp;
  const auto timing =
    timing_from_eligible(oldest, newest, t0, config, sel.eligible.size());
  out.n_used = sel.eligible.size();
  out.history_span_s = timing.span_s;
  out.newest_age_s = timing.age_s;
  if (timing.status != HistoricalPositionStatus::Ok) {
    out.status = timing.status;
    return out;
  }

  const double h_ref = observations[sel.eligible.back()].altitude;
  out.used_position_centering = true;

  std::vector<double> tau;
  std::vector<double> vals;
  std::vector<double> weights;
  tau.reserve(sel.eligible.size());
  vals.reserve(sel.eligible.size());
  weights.reserve(sel.eligible.size());
  for (std::size_t idx : sel.eligible) {
    bool ok_tau = false;
    const double dt = tau_seconds(observations[idx].stamp, t0, ok_tau);
    if (!ok_tau) {
      out.status = HistoricalPositionStatus::InvalidInput;
      return out;
    }
    tau.push_back(dt);
    vals.push_back(observations[idx].altitude - h_ref);
    weights.push_back(1.0);
  }

  const auto fit = weighted_linear_regression_at_zero(tau, vals, weights);
  if (!fit.ok) {
    out.status = HistoricalPositionStatus::NumericalFailure;
    out.temporal_denom = fit.temporal_denom;
    out.residual_rms_m = fit.residual_rms;
    return out;
  }
  // Scalar helper may accept degenerate timestamps with slope 0; reject those.
  if (!(fit.temporal_denom >
          1e-18 * std::max(1.0, static_cast<double>(fit.n_used))))
  {
    out.status = HistoricalPositionStatus::NumericalFailure;
    out.temporal_denom = fit.temporal_denom;
    out.residual_rms_m = fit.residual_rms;
    return out;
  }

  out.status = HistoricalPositionStatus::Ok;
  out.altitude = fit.intercept + h_ref;
  out.v_z = fit.slope;
  out.residual_rms_m = fit.residual_rms;
  out.temporal_denom = fit.temporal_denom;
  return out;
}

HistoricalSplitPositionResult estimate_historical_position_xy_altitude(
  const std::vector<TimestampedPositionXy> & xy_observations,
  const std::vector<TimestampedAltitude> & altitude_observations,
  Timestamp t0,
  const HistoricalPositionConfig & config)
{
  HistoricalSplitPositionResult out;
  out.horizontal =
    estimate_historical_position_xy(xy_observations, t0, config);
  out.vertical =
    estimate_historical_altitude(altitude_observations, t0, config);
  return out;
}

}  // namespace nam
