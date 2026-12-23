#ifndef NAM_HISTORICAL_NAVIGATION_INITIALIZATION_HPP
#define NAM_HISTORICAL_NAVIGATION_INITIALIZATION_HPP

// Historical initial navigation state and covariance assembly (NAM-A2a.6b2b.3
// Gate A). Consumes a successful HistoricalReadinessResult; does not re-run
// regressions. omega_B := 0 (attitude slope diagnostic only). Block-diagonal
// P with configured historical uncertainties — no sample-count reduction.
// Independently testable; does not own a filter or lifecycle.

#include "historical_navigation_collector.hpp"
#include "nam_types.hpp"
#include "navigation_initialization.hpp"
#include "timestamp.hpp"

#include <armadillo>

namespace nam
{

enum class HistoricalInitAssemblyStatus
{
  Ok = 0,
  IncompleteReadiness,
  InvalidInput,
  NumericalFailure
};

// Configured historical initial uncertainties (stddevs; squared once → P).
struct HistoricalInitializationUncertaintyConfig
{
  double sigma_att_x{0.05};  // rad
  double sigma_att_y{0.05};
  double sigma_att_z{0.05};
  double sigma_pos_x{1.0};   // m
  double sigma_pos_y{1.0};
  double sigma_pos_z{1.5};
  double sigma_v{2.0};       // m/s isotropic
  double sigma_omega{0.5};   // rad/s — reuse Sigma_init_omega semantics

  bool is_valid() const;

  arma::mat::fixed<3, 3> R_theta() const;
  arma::mat::fixed<3, 3> P_position() const;
  arma::mat::fixed<3, 3> P_velocity() const;
  arma::mat::fixed<3, 3> P_omega() const;
};

struct HistoricalNavigationInitialEstimate
{
  HistoricalInitAssemblyStatus status = HistoricalInitAssemblyStatus::InvalidInput;
  Timestamp t0{0};
  NavigationState state;
  arma::mat covariance;  // 13×13 when Ok

  HistoricalNavigationInitialEstimate()
  : covariance(kNavStateDim, kNavStateDim, arma::fill::zeros)
  {
  }

  bool ok() const { return status == HistoricalInitAssemblyStatus::Ok; }
};

// Assemble x0 / P0 from a complete historical readiness result.
// On failure, outputs are left unchanged (atomicity).
HistoricalInitAssemblyStatus build_historical_navigation_initial_estimate(
  const HistoricalReadinessResult & readiness,
  const HistoricalInitializationUncertaintyConfig & uncertainty,
  NavigationState & state_out,
  arma::mat & covariance_out,
  Timestamp & t0_out);

HistoricalInitAssemblyStatus build_historical_navigation_initial_estimate(
  const HistoricalReadinessResult & readiness,
  const HistoricalInitializationUncertaintyConfig & uncertainty,
  HistoricalNavigationInitialEstimate & estimate_out);

// Commit through NavigationFilter::initialize (atomic on filter).
HistoricalInitAssemblyStatus initialize_navigation_from_historical_estimate(
  NavigationFilter & filter,
  const HistoricalReadinessResult & readiness,
  const HistoricalInitializationUncertaintyConfig & uncertainty,
  Timestamp & committed_t0_out);

}  // namespace nam

#endif  // NAM_HISTORICAL_NAVIGATION_INITIALIZATION_HPP
