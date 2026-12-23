#include "synthetic_metrics.hpp"

#include "quaternion_math.hpp"

#include <cmath>
#include <limits>

namespace nam
{
namespace synthetic
{

double quaternion_geodesic_rad(
  const arma::vec::fixed<4> & q_est,
  const arma::vec::fixed<4> & q_true)
{
  const double d = std::abs(arma::dot(q_est, q_true));
  const double c = std::min(1.0, std::max(0.0, d));
  return 2.0 * std::acos(c);
}

NavigationAccuracySummary evaluate_navigation_accuracy(
  const NavigationFilter & filter,
  const TruthNavigation & truth)
{
  NavigationAccuracySummary s;
  const auto nav = filter.state();
  const arma::vec::fixed<3> p_err = nav.position_world() - truth.p_WA;
  s.pos_xy_rmse = std::hypot(p_err(0), p_err(1));
  s.pos_z_rmse = std::abs(p_err(2));
  s.pos_3d_rmse = arma::norm(p_err);
  s.att_rmse_deg = quaternion_geodesic_rad(nav.quaternion(), truth.q_WA) * 180.0 / M_PI;
  s.vel_rmse = arma::norm(nav.velocity_world() - truth.v_WA);
  s.omega_rmse = arma::norm(nav.omega_body() - truth.omega_A);
  s.max_horiz_pos_err = s.pos_xy_rmse;
  return s;
}

MapAccuracySummary evaluate_map_accuracy(
  const NavigationFilter & filter,
  const std::vector<GroundTruthLandmark> & truth,
  const std::vector<GroundTruthLandmark> & initial_estimates)
{
  MapAccuracySummary s;
  double sum_init = 0.0;
  double sum_final = 0.0;
  int n = 0;
  for (const auto & gt : truth) {
    const auto p_final = filter.landmark_position(gt.id);
    if (!p_final) {
      continue;
    }
    arma::vec::fixed<3> p_init = gt.m_W;
    for (const auto & init : initial_estimates) {
      if (init.id == gt.id) {
        p_init = init.m_W;
        break;
      }
    }
    sum_init += arma::norm(p_init - gt.m_W);
    sum_final += arma::norm(*p_final - gt.m_W);
    ++n;
  }
  s.evaluated_count = n;
  if (n > 0) {
    s.initial_rmse = sum_init / n;
    s.final_rmse = sum_final / n;
  }
  return s;
}

CovarianceDiagnostic diagnose_covariance(const arma::mat & P)
{
  CovarianceDiagnostic d;
  if (!is_finite_mat(P) || P.n_rows != P.n_cols) {
    d.min_eig = -std::numeric_limits<double>::infinity();
    return d;
  }
  arma::mat Ps = 0.5 * (P + P.t());
  d.asymmetry = arma::abs(P - P.t()).max();
  arma::vec eig;
  if (!arma::eig_sym(eig, Ps)) {
    return d;
  }
  d.min_eig = eig.min();
  d.max_eig = eig.max();
  const double scale = std::max(1e-12, std::max(std::abs(d.min_eig), d.max_eig));
  d.psd_relative_residual = std::max(0.0, -d.min_eig) / scale;
  return d;
}

NavIndependenceCheck compare_navigation_marginals(
  const NavigationFilter & a,
  const NavigationFilter & b)
{
  NavIndependenceCheck c;
  const arma::vec xa = a.augmented_state().subvec(0, kNavStateDim - 1);
  const arma::vec xb = b.augmented_state().subvec(0, kNavStateDim - 1);
  c.max_x_nav_norm = arma::norm(xa - xb);
  const arma::mat Pa = a.augmented_covariance().submat(
    0, 0, kNavStateDim - 1, kNavStateDim - 1);
  const arma::mat Pb = b.augmented_covariance().submat(
    0, 0, kNavStateDim - 1, kNavStateDim - 1);
  c.max_P_rr_norm = arma::abs(Pa - Pb).max();
  return c;
}

}  // namespace synthetic
}  // namespace nam