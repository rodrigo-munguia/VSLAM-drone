#ifndef NAM_NAVIGATION_PROCESS_NOISE_HPP
#define NAM_NAVIGATION_PROCESS_NOISE_HPP

// Six-input acceleration process noise (NAM-A2a.4a).
//
// Disturbance n = [alpha_B(3), accel_W(3)]  (rad/s² body FLU, m/s² world ENU).
// Nominal expected value is zero. Assumed piecewise-constant over one
// mathematical prediction interval and independent between intervals.
//
// Acceleration-driven discrete transition (original prior throughout):
//   φ = a_ω ω⁻ + b_ω α_B          (integrated rotation-vector approximation)
//   q⁺ = normalize(q⁻ ⊗ Exp_q(φ))
//   ω⁺ = d_ω ω⁻ + a_ω α_B
//   p⁺ = p⁻ + a_v v⁻ + b_v a_W
//   v⁺ = d_v v⁻ + a_v a_W
//
// Rotational note: φ is exact for constant-axis rotation; for nonparallel
// ω and α it is an accepted short-interval approximation (not a Magnus map).
//
// Analytical noise Jacobian at n = 0 (13×6):
//   G = [ G_qα    0    ]
//       [ a_ω I3  0    ]
//       [  0    b_v I3 ]
//       [  0    a_v I3 ]
//   G_qα = b_ω J_norm(u) L(q⁻) J_exp(φ₀),  φ₀ = a_ω ω⁻
//
// Q_n = blkdiag(σ_α² I3, σ_a² I3);  Q_d = G Q_n Gᵀ  (induced, rank ≤ 6).
//
// Integrated P⁺ = F P⁻ Fᵀ + Q_d lives in navigation_filter (NAM-A2a.4b).

#include "nam_types.hpp"
#include "navigation_model.hpp"

#include <armadillo>
#include <cmath>

namespace nam
{

constexpr int kNoiseDim = 6;
constexpr int kAlphaIdx0 = 0;
constexpr int kAlphaDim = 3;
constexpr int kAccelIdx0 = 3;
constexpr int kAccelDim = 3;

// Small-argument threshold for second_integrated_decay: |λ dt| < this uses
// the truncated series for (z + expm1(-z))/z².
constexpr double kSecondDecaySmallZ = 1e-5;

// n = [α_B, a_W]. Zero() is the mathematical zero-disturbance reference.
struct AccelerationDisturbance
{
  arma::vec n;

  AccelerationDisturbance()
  : n(kNoiseDim, arma::fill::zeros)
  {
  }

  explicit AccelerationDisturbance(const arma::vec & disturbance)
  : n(disturbance)
  {
  }

  static AccelerationDisturbance Zero()
  {
    return AccelerationDisturbance();
  }

  bool has_exact_dimension() const
  {
    return static_cast<int>(n.n_elem) == kNoiseDim;
  }

  bool is_finite() const
  {
    return is_finite_vec(n);
  }

  arma::vec::fixed<3> alpha_body() const
  {
    arma::vec::fixed<3> a;
    a = n.subvec(kAlphaIdx0, kAlphaIdx0 + kAlphaDim - 1);
    return a;
  }

  arma::vec::fixed<3> accel_world() const
  {
    arma::vec::fixed<3> a;
    a = n.subvec(kAccelIdx0, kAccelIdx0 + kAccelDim - 1);
    return a;
  }

  void set_alpha_body(const arma::vec::fixed<3> & alpha)
  {
    n.subvec(kAlphaIdx0, kAlphaIdx0 + kAlphaDim - 1) = alpha;
  }

  void set_accel_world(const arma::vec::fixed<3> & accel)
  {
    n.subvec(kAccelIdx0, kAccelIdx0 + kAccelDim - 1) = accel;
  }
};

// Isotropic independent acceleration noise std-devs (not spectral densities).
// Defaults are mathematical zeros; operational tuning is deferred.
struct AccelerationNoiseConfig
{
  double sigma_alpha = 0.0;  // rad/s²
  double sigma_accel = 0.0;  // m/s²

  bool is_valid() const
  {
    return std::isfinite(sigma_alpha) && std::isfinite(sigma_accel) &&
           sigma_alpha >= 0.0 && sigma_accel >= 0.0;
  }
};

// b(λ, dt) = [dt − a(λ, dt)] / λ;  b(0, dt) = ½ dt²;  b(λ, 0) = 0.
// Stable near λ dt → 0 via series of (z + expm1(-z))/z².
double second_integrated_decay(double lambda, double dt);

// Acceleration-driven transition. Zero disturbance recovers the nominal map.
// On failure, predicted is left unchanged; prior / disturbance never mutated.
bool predict_navigation_state_with_acceleration(
  const NavigationState & prior,
  const AccelerationDisturbance & disturbance,
  double dt,
  const MotionModelConfig & config,
  NavigationState & predicted);

// Analytical G = ∂f/∂n |_{n=0}  (13×6), evaluated at the original prior.
bool compute_navigation_noise_jacobian(
  const NavigationState & prior,
  double dt,
  const MotionModelConfig & config,
  arma::mat & G_out);

// Q_n = blkdiag(σ_α² I3, σ_a² I3)  (6×6).
bool compute_acceleration_noise_covariance(
  const AccelerationNoiseConfig & noise_config,
  arma::mat & Qn_out);

// Q_d = G Q_n Gᵀ  (13×13). Does not form F P Fᵀ + Q_d.
bool compute_navigation_process_covariance(
  const NavigationState & prior,
  double dt,
  const MotionModelConfig & motion_config,
  const AccelerationNoiseConfig & noise_config,
  arma::mat & Qd_out);

}  // namespace nam

#endif  // NAM_NAVIGATION_PROCESS_NOISE_HPP
