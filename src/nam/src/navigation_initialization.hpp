#ifndef NAM_NAVIGATION_INITIALIZATION_HPP
#define NAM_NAVIGATION_INITIALIZATION_HPP

// Navigation initialization from external measurements (NAM-A2a.6a).
//
// Required: attitude (q_WB, R_theta [rad²]) and complete position
//   (XYZ with R_xyz, or XY+altitude with R_xy and altitude_variance).
// Optional: world-frame linear velocity (v_W, R_v [m²/s²]).
//
// Unobserved: omega_B = 0 with configured P_omega [rad²/s²];
//   if no velocity, v_W = 0 with configured P_v_unobserved [m²/s²]
//   (zero estimate is NOT a zero-velocity measurement).
//
// Preserves external ENU/FLU alignment — no yaw_at_home / alt_at_home /
// position-origin latch. Assumes caller-coherent epoch (timing in A2a.6b).
// Block-diagonal P: attitude ⊥ ω ⊥ position ⊥ velocity (within-block
// correlations preserved). Does not auto-fuse init measurements via updates.

#include "nam_types.hpp"
#include "navigation_filter.hpp"

#include <armadillo>
#include <cmath>

namespace nam
{

enum class PositionInitializationPath
{
  None = 0,
  Xyz,
  XyAltitude
};

enum class InitializationReadiness
{
  Ready = 0,
  MissingRequired,
  InvalidInput,
  NumericalFailure
};

// Uncertainties for unobserved angular / (optional) linear velocity.
// Units: P_omega [rad²/s²], P_v_unobserved [m²/s²] — variances, not σ.
// Default construction is intentionally invalid (zero blocks) so missing
// configuration cannot silently produce overconfident initialization.
struct NavigationInitializationConfig
{
  arma::mat::fixed<3, 3> initial_angular_velocity_covariance;
  arma::mat::fixed<3, 3> unobserved_linear_velocity_covariance;

  NavigationInitializationConfig()
  {
    initial_angular_velocity_covariance.zeros();
    unobserved_linear_velocity_covariance.zeros();
  }

  // Build isotropic PD blocks from standard deviations (squared internally).
  static NavigationInitializationConfig FromIsotropicStddevs(
    double sigma_omega_rad_s, double sigma_v_unobserved_m_s);

  bool is_valid() const;
};

// Complete candidate initialization measurement set (ROS-independent).
// Position paths are mutually exclusive via position_path.
// has_velocity distinguishes absent vs supplied (invalid supplied → reject).
struct NavigationInitializationMeasurements
{
  bool has_attitude = false;
  arma::vec::fixed<4> q_WB;
  arma::mat::fixed<3, 3> R_theta;

  PositionInitializationPath position_path = PositionInitializationPath::None;
  arma::vec::fixed<3> p_xyz;
  arma::mat::fixed<3, 3> R_xyz;
  arma::vec::fixed<2> p_xy;
  arma::mat::fixed<2, 2> R_xy;
  double altitude = 0.0;
  double altitude_variance = 0.0;  // [m²]

  bool has_velocity = false;
  arma::vec::fixed<3> v_W;
  arma::mat::fixed<3, 3> R_v;

  NavigationInitializationMeasurements()
  {
    q_WB = quat_identity_storage();
    R_theta.zeros();
    p_xyz.zeros();
    R_xyz.zeros();
    p_xy.zeros();
    R_xy.zeros();
    v_W.zeros();
    R_v.zeros();
  }

  void set_attitude(
    const arma::vec::fixed<4> & q_measured_WB,
    const arma::mat::fixed<3, 3> & angular_covariance);

  // Mutually exclusive with set_position_xy_altitude.
  void set_position_xyz(
    const arma::vec::fixed<3> & position_W,
    const arma::mat::fixed<3, 3> & position_covariance);

  // Mutually exclusive with set_position_xyz.
  // Assumes independence between XY and altitude (block-diagonal R_position).
  void set_position_xy_altitude(
    const arma::vec::fixed<2> & position_xy,
    const arma::mat::fixed<2, 2> & xy_covariance,
    double altitude_m,
    double altitude_variance_m2);

  void set_velocity_world(
    const arma::vec::fixed<3> & velocity_W,
    const arma::mat::fixed<3, 3> & velocity_covariance);

  void clear_velocity();

private:
  static arma::vec::fixed<4> quat_identity_storage()
  {
    arma::vec::fixed<4> q;
    q.zeros();
    q(0) = 1.0;
    return q;
  }
};

// B(q) = ∂(q ⊗ Exp(δθ))/∂δθ |₀ = L(q) J_exp(0)  (4×3).
bool quaternion_right_perturbation_jacobian(
  const arma::vec::fixed<4> & q_unit,
  arma::mat::fixed<4, 3> & B_out);

// P_qq = B R_theta Bᵀ  (4×4, rank ≤ 3, radial null).
bool construct_initial_quaternion_covariance(
  const arma::vec::fixed<4> & q_unit,
  const arma::mat::fixed<3, 3> & R_theta,
  arma::mat::fixed<4, 4> & P_qq_out);

// Readiness / validation without constructing outputs.
InitializationReadiness evaluate_initialization_readiness(
  const NavigationInitializationMeasurements & measurements,
  const NavigationInitializationConfig & config);

// Build candidate state and 13×13 covariance. On failure, outputs unchanged.
InitializationReadiness build_navigation_initial_estimate(
  const NavigationInitializationMeasurements & measurements,
  const NavigationInitializationConfig & config,
  NavigationState & state_out,
  arma::mat & covariance_out);

// Build candidate then commit via NavigationFilter::initialize (atomic).
InitializationReadiness initialize_navigation_from_measurements(
  NavigationFilter & filter,
  const NavigationInitializationMeasurements & measurements,
  const NavigationInitializationConfig & config);

}  // namespace nam

#endif  // NAM_NAVIGATION_INITIALIZATION_HPP
