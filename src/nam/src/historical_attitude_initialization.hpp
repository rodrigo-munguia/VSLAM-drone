#ifndef NAM_HISTORICAL_ATTITUDE_INITIALIZATION_HPP
#define NAM_HISTORICAL_ATTITUDE_INITIALIZATION_HPP

// Historical quaternion attitude initialization kernel (NAM-A2a.6b2b.1a).
//
// Causal, recency-weighted linear regression of local right-composed rotation
// vectors about a fixed newest-in-window reference quaternion:
//
//   q_i = q_ref ⊗ Exp(phi_i)
//   phi_i ≈ phi_0 + s_phi * tau_i ,   tau_i = (t_i - t0) [s]
//   q_initial = normalize(q_ref ⊗ Exp(phi_0))
//
// Does not select t0, own history, or modify any estimator. Angular slope
// s_phi is diagnostic only — omega_B remains zero under the existing init
// policy. No implicit instantaneous fallback on failure.

#include "quaternion_math.hpp"
#include "timestamp.hpp"
#include "timestamped_navigation_measurements.hpp"

#include <armadillo>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace nam
{

struct HistoricalAttitudeConfig
{
  // Causal regression window duration [s]. Strictly positive.
  double window_s{1.0};
  // Minimum distinct valid observations inside the window (≥ 2).
  std::size_t min_samples{10};
  // Minimum (newest - oldest) among used samples [s].
  double min_span_s{0.5};
  // Maximum (t0 - newest_used) [s]; nonnegative.
  double max_age_s{0.1};
  // Operational max ||phi_i|| and ||phi_0|| [rad]. PROVISIONAL (~160°).
  // Distinct from the mathematical π branch cut of Log_q.
  double max_relative_rotation_rad{2.8};

  bool is_valid() const;
};

enum class HistoricalAttitudeStatus
{
  Ok = 0,
  InsufficientSamples,
  InsufficientSpan,
  StaleHistory,
  InvalidInput,
  Nonchronological,
  DuplicateTimestamps,
  GeometryUnsupported,
  NumericalFailure
};

struct HistoricalAttitudeResult
{
  HistoricalAttitudeStatus status = HistoricalAttitudeStatus::InvalidInput;
  arma::vec::fixed<4> q_initial;  // valid only if status == Ok
  Timestamp t0{0};
  Timestamp q_ref_stamp{0};
  std::size_t n_supplied{0};
  std::size_t n_used{0};
  std::size_t n_excluded_window{0};
  double history_span_s{0.0};
  double newest_age_s{0.0};
  double max_relative_rotation_rad{0.0};
  arma::vec::fixed<3> phi0;
  arma::vec::fixed<3> slope_rad_s;  // diagnostic local angular slope
  double residual_rms_rad{0.0};
  double temporal_denom{0.0};

  HistoricalAttitudeResult()
  {
    q_initial = quat_identity();
    phi0.zeros();
    slope_rad_s.zeros();
  }

  bool ok() const { return status == HistoricalAttitudeStatus::Ok; }
};

// Estimate attitude at t0 from chronologically ordered TimestampedAttitude
// observations (strictly increasing stamps; duplicates rejected).
HistoricalAttitudeResult estimate_historical_attitude(
  const std::vector<TimestampedAttitude> & observations,
  Timestamp t0,
  const HistoricalAttitudeConfig & config);

}  // namespace nam

#endif  // NAM_HISTORICAL_ATTITUDE_INITIALIZATION_HPP
