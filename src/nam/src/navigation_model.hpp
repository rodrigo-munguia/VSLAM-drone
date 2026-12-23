#ifndef NAM_NAVIGATION_MODEL_HPP
#define NAM_NAVIGATION_MODEL_HPP

// Nominal free-motion discrete navigation transition (NAM-A2a.2).
//
// Continuous-time nominal model (deterministic part):
//   q_dot     = 0.5 * q ⊗ [0, omega_B]
//   omega_dot = -lambda_omega * omega_B     (isotropic, body FLU)
//   p_dot     = v_W                        (world ENU)
//   v_dot     = -lambda_v * v_W            (isotropic, world ENU)
//
// Closed-form discrete transition (all terms from the original prior):
//   d_ω = exp(-λ_ω dt),  a_ω = ∫_0^dt exp(-λ_ω τ) dτ
//   d_v = exp(-λ_v dt),  a_v = ∫_0^dt exp(-λ_v τ) dτ
//   q⁺ = normalize( q⁻ ⊗ Exp_q(a_ω ω⁻) )
//   ω⁺ = d_ω ω⁻
//   p⁺ = p⁻ + a_v v⁻
//   v⁺ = d_v v⁻
//
// Attitude closed form is exact under isotropic angular damping (ω axis fixed).
// World-frame v means position propagation does not depend on attitude.
//
// Analytical F = ∂f/∂x_prior lives in navigation_jacobians.hpp (NAM-A2a.3).
// Acceleration-driven stochastic extension: navigation_process_noise.hpp
// (NAM-A2a.4a). Integrated F P Fᵀ + G Q_n Gᵀ deferred to NAM-A2a.4b.

#include "nam_types.hpp"

#include <armadillo>
#include <cmath>

namespace nam
{

// Damping coefficients λ [1/s]. Relationship to time constant: λ = 1/τ.
// Defaults are undamped (constant ω and v).
struct MotionModelConfig
{
  double lambda_omega = 0.0;
  double lambda_v = 0.0;

  bool is_valid() const
  {
    return std::isfinite(lambda_omega) && std::isfinite(lambda_v) &&
           lambda_omega >= 0.0 && lambda_v >= 0.0;
  }
};

// decay(λ, dt) = exp(-λ dt); decay(0, dt) = 1.
double decay(double lambda, double dt);

// ∫_0^dt exp(-λ τ) dτ; at λ = 0 equals dt.
// Uses -expm1(-λ dt)/λ for λ > 0 to avoid cancellation.
double integrated_decay(double lambda, double dt);

// Nonmutating nominal transition. On failure, predicted is left unchanged
// and prior is never modified.
//
// Quaternion contract:
// - Accepts finite, normalizable prior quaternions.
// - Composes q_prior ⊗ Exp_q(a_ω ω_prior), then normalizes the result.
// - Rejects near-zero / nonfinite quaternion norms; no silent identity.
// - Does not unconditionally canonicalize sign.
// - dt = 0 with a unit prior preserves the physical state; a nonunit but
//   normalizable prior is normalized (documented contract).
bool predict_navigation_state(
  const NavigationState & prior,
  double dt,
  const MotionModelConfig & config,
  NavigationState & predicted);

}  // namespace nam

#endif  // NAM_NAVIGATION_MODEL_HPP
