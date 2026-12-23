#ifndef NAM_HISTORICAL_POSITION_INITIALIZATION_HPP
#define NAM_HISTORICAL_POSITION_INITIALIZATION_HPP

// Historical world-frame position and linear-velocity initialization
// (NAM-A2a.6b2b.1b).
//
// Constant-velocity model at an explicit epoch t0:
//   p_i = p_0 + v_0 * tau_i + ε_i ,  tau_i = (t_i - t0) [s]
// Uniform weights via the existing weighted_linear_regression utility.
//
// Paths: complete XYZ, or independent XY + altitude (ENU Z). Estimates remain
// in world ENU — no body-frame velocity conversion, no origin latch.
// Independent of Velocity_aiding_enable. No silent fabrication of missing
// components. No complete covariance assembly.

#include "timestamp.hpp"
#include "timestamped_navigation_measurements.hpp"

#include <armadillo>
#include <cstddef>
#include <vector>

namespace nam
{

struct HistoricalPositionConfig
{
  double window_s{3.0};
  std::size_t min_samples{5};
  double min_span_s{1.0};
  double max_age_s{0.3};

  bool is_valid() const;
};

enum class HistoricalPositionStatus
{
  Ok = 0,
  InsufficientSamples,
  InsufficientSpan,
  StaleHistory,
  InvalidInput,
  Nonchronological,
  DuplicateTimestamps,
  NumericalFailure
};

struct HistoricalPositionXyzResult
{
  HistoricalPositionStatus status = HistoricalPositionStatus::InvalidInput;
  arma::vec::fixed<3> p_W;
  arma::vec::fixed<3> v_W;
  Timestamp t0{0};
  std::size_t n_supplied{0};
  std::size_t n_used{0};
  std::size_t n_excluded_window{0};
  double history_span_s{0.0};
  double newest_age_s{0.0};
  double residual_rms_m{0.0};
  double temporal_denom{0.0};
  bool used_position_centering{false};

  HistoricalPositionXyzResult()
  {
    p_W.zeros();
    v_W.zeros();
  }

  bool ok() const { return status == HistoricalPositionStatus::Ok; }
};

struct HistoricalPositionXyResult
{
  HistoricalPositionStatus status = HistoricalPositionStatus::InvalidInput;
  arma::vec::fixed<2> p_xy;
  arma::vec::fixed<2> v_xy;
  Timestamp t0{0};
  std::size_t n_supplied{0};
  std::size_t n_used{0};
  std::size_t n_excluded_window{0};
  double history_span_s{0.0};
  double newest_age_s{0.0};
  double residual_rms_m{0.0};
  double temporal_denom{0.0};
  bool used_position_centering{false};

  HistoricalPositionXyResult()
  {
    p_xy.zeros();
    v_xy.zeros();
  }

  bool ok() const { return status == HistoricalPositionStatus::Ok; }
};

struct HistoricalAltitudeResult
{
  HistoricalPositionStatus status = HistoricalPositionStatus::InvalidInput;
  double altitude{0.0};
  double v_z{0.0};
  Timestamp t0{0};
  std::size_t n_supplied{0};
  std::size_t n_used{0};
  std::size_t n_excluded_window{0};
  double history_span_s{0.0};
  double newest_age_s{0.0};
  double residual_rms_m{0.0};
  double temporal_denom{0.0};
  bool used_position_centering{false};

  bool ok() const { return status == HistoricalPositionStatus::Ok; }
};

// Assembled ENU translation when both horizontal and vertical regressions succeed.
struct HistoricalTranslationEstimate
{
  arma::vec::fixed<3> p_W;
  arma::vec::fixed<3> v_W;

  HistoricalTranslationEstimate()
  {
    p_W.zeros();
    v_W.zeros();
  }
};

// Combined split-path view. complete_ok only when both sub-results succeed.
// Missing components are never fabricated.
struct HistoricalSplitPositionResult
{
  HistoricalPositionXyResult horizontal;
  HistoricalAltitudeResult vertical;

  bool complete_ok() const { return horizontal.ok() && vertical.ok(); }

  // Checked assembly: on success fills out and returns true. On failure returns
  // false and leaves out unchanged (no silent zero fabrication).
  bool try_assemble_complete(HistoricalTranslationEstimate & out) const;
};

HistoricalPositionXyzResult estimate_historical_position_xyz(
  const std::vector<TimestampedPositionXyz> & observations,
  Timestamp t0,
  const HistoricalPositionConfig & config);

HistoricalPositionXyResult estimate_historical_position_xy(
  const std::vector<TimestampedPositionXy> & observations,
  Timestamp t0,
  const HistoricalPositionConfig & config);

HistoricalAltitudeResult estimate_historical_altitude(
  const std::vector<TimestampedAltitude> & observations,
  Timestamp t0,
  const HistoricalPositionConfig & config);

// Runs independent XY and altitude regressions; does not invent missing parts.
HistoricalSplitPositionResult estimate_historical_position_xy_altitude(
  const std::vector<TimestampedPositionXy> & xy_observations,
  const std::vector<TimestampedAltitude> & altitude_observations,
  Timestamp t0,
  const HistoricalPositionConfig & config);

}  // namespace nam

#endif  // NAM_HISTORICAL_POSITION_INITIALIZATION_HPP
