#ifndef EKF_QUAT_SYSTEM_INIT_HPP
#define EKF_QUAT_SYSTEM_INIT_HPP

// LSLAM-QUAT-A7a: quaternion system initialization (Modes 0/1/2) and initial
// P_qq construction. Isolated / test-callable; operational dispatch deferred
// to A7b. Does not revive legacy init_quat_system_state.

#include <armadillo>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace localslam
{

// ---------------------------------------------------------------------------
// Initial quaternion covariance (nav→body, left Exp composition)
// ---------------------------------------------------------------------------
//
// Local rotational uncertainty δθ (body / relative axes):
//   q(δθ) = Exp(δθ) ⊗ q0
//   B = ∂q/∂δθ |_0 = R_mult(q0) J_Exp(0)   (4×3)
//   P_qq = B R_θ Bᵀ
//
// Sign of Exp(±δθ) cancels in P_qq. R_θ reuses existing Mode-0 Euler attitude
// variances 0.01 rad² on each axis (local rotational interpretation; not
// independent quaternion-component variances). Rank ≤ 3 with radial null.

bool quaternion_left_perturbation_jacobian(
  const arma::vec::fixed<4> & q_unit,
  arma::mat::fixed<4, 3> & B_out);

bool construct_initial_quaternion_covariance_nav_to_body(
  const arma::vec::fixed<4> & q_unit,
  const arma::mat::fixed<3, 3> & R_theta,
  arma::mat::fixed<4, 4> & P_qq_out);

/** Default R_θ matching Euler Mode-0 p_ini attitude entries (0.01 each). */
arma::mat::fixed<3, 3> default_initial_attitude_R_theta();

/** Build 13×13 robot P: P_qq from R_θ; ω / p / v diagonals match Euler p_ini. */
bool construct_initial_robot_covariance_quat(
  const arma::vec::fixed<4> & q_unit,
  arma::mat::fixed<13, 13> & P_out);

// ---------------------------------------------------------------------------
// Historical quaternion attitude (Mode 1/2 kernel)
// ---------------------------------------------------------------------------
//
// Adapted from NAM right-compose regression to LocalSLAM left composition:
//   q(t+dt) = Exp(-ω_b dt) ⊗ q(t)
//   ⇒ relative to newest q_ref:  q_i = Exp(φ_i) ⊗ q_ref
//   ⇒ φ_i = Log(q_i ⊗ conj(q_ref))
//   φ_i ≈ φ_0 + s · τ_i ,  τ_i = (t_i - t0)
//   q_initial = normalize(Exp(φ_0) ⊗ q_ref)
//   ω_body ≈ −s   (diagnostic; Mode 1/2 state still seeds ω=0 per LS policy)
//
// Window / sample / age / coverage policies match LocalSLAM HistoricalOrientation
// defaults (not NAM config transplant).

struct QuatAttitudeHistorySample
{
  int64_t time_ns{0};
  arma::vec::fixed<4> q_n2b;  // nav→body WXYZ (need not be pre-normalized)
};

struct QuatHistoricalAttitudeConfig
{
  double window_s{1.0};
  std::size_t min_samples{10};
  double max_latest_age_s{0.1};
  double min_coverage_s{0.5};
  /** Operational max ||φ|| [rad]; below Log π branch (~160°). */
  double max_relative_rotation_rad{2.8};
};

struct QuatHistoricalAttitudeResult
{
  bool ok{false};
  bool used_regression{false};
  bool used_fallback_single{false};
  arma::vec::fixed<4> q_initial;
  arma::vec::fixed<3> omega_body;  // −slope; not written to state by Mode1/2
  arma::vec::fixed<3> phi0;
  arma::vec::fixed<3> slope_rad_s;
  int64_t t0_ns{0};
  std::size_t n_samples{0};
  double coverage_s{0.0};
  double latest_age_s{0.0};
  double residual_rms_rad{0.0};
  std::string reject_reason;
  std::string detail;

  QuatHistoricalAttitudeResult()
  {
    q_initial = arma::vec::fixed<4>({1.0, 0.0, 0.0, 0.0});
    omega_body.zeros();
    phi0.zeros();
    slope_rad_s.zeros();
  }
};

QuatHistoricalAttitudeResult estimate_historical_attitude_quat(
  const std::vector<QuatAttitudeHistorySample> & samples,
  int64_t t0_ns,
  const QuatHistoricalAttitudeConfig & cfg,
  int64_t now_ns = 0);

/** Convert Euler rpy → unit nav→body quaternion via Euler_to_Ra2b. */
bool euler_rpy_to_nav_to_body_quaternion(
  double roll, double pitch, double yaw,
  arma::vec::fixed<4> & q_out);

/**
 * Body velocity from navigation-frame horizontal velocity using accepted
 * LocalSLAM convention: v_body = R(q) * v_nav  (R(q)=Rn2r).
 */
bool nav_velocity_to_body(
  const arma::vec::fixed<4> & q_n2b,
  double v_nav_x, double v_nav_y, double v_nav_z,
  arma::vec::fixed<3> & v_body_out);

}  // namespace localslam

#endif  // EKF_QUAT_SYSTEM_INIT_HPP
