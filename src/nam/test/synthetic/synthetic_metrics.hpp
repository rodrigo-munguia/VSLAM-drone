#ifndef NAM_TEST_SYNTHETIC_METRICS_HPP
#define NAM_TEST_SYNTHETIC_METRICS_HPP

#include "navigation_filter.hpp"
#include "synthetic_types.hpp"

namespace nam
{
namespace synthetic
{

struct NavigationAccuracySummary
{
  double pos_xy_rmse = 0.0;
  double pos_z_rmse = 0.0;
  double pos_3d_rmse = 0.0;
  double att_rmse_deg = 0.0;
  double vel_rmse = 0.0;
  double omega_rmse = 0.0;
  double max_horiz_pos_err = 0.0;
};

struct MapAccuracySummary
{
  double initial_rmse = 0.0;
  double final_rmse = 0.0;
  int evaluated_count = 0;
};

struct CovarianceDiagnostic
{
  double min_eig = 0.0;
  double max_eig = 0.0;
  double psd_relative_residual = 0.0;
  double asymmetry = 0.0;
};

double quaternion_geodesic_rad(
  const arma::vec::fixed<4> & q_est,
  const arma::vec::fixed<4> & q_true);

NavigationAccuracySummary evaluate_navigation_accuracy(
  const NavigationFilter & filter,
  const TruthNavigation & truth);

MapAccuracySummary evaluate_map_accuracy(
  const NavigationFilter & filter,
  const std::vector<GroundTruthLandmark> & truth,
  const std::vector<GroundTruthLandmark> & initial_estimates);

CovarianceDiagnostic diagnose_covariance(const arma::mat & P);

struct NavIndependenceCheck
{
  double max_x_nav_norm = 0.0;
  double max_P_rr_norm = 0.0;
};

NavIndependenceCheck compare_navigation_marginals(
  const NavigationFilter & a,
  const NavigationFilter & b);

}  // namespace synthetic
}  // namespace nam

#endif