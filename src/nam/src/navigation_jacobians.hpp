#ifndef NAM_NAVIGATION_JACOBIANS_HPP
#define NAM_NAVIGATION_JACOBIANS_HPP

// Analytical discrete transition Jacobian F = ∂f/∂x_prior (NAM-A2a.3).
//
// Differentiates the actual predict_navigation_state() map:
//   q⁺ = normalize(q⁻ ⊗ Exp_q(a_ω ω⁻))
//   ω⁺ = d_ω ω⁻
//   p⁺ = p⁻ + a_v v⁻
//   v⁺ = d_v v⁻
//
// Complete 13×13 block structure (state order q, ω, p, v):
//
//   F = [ F_qq    F_qω     0      0   ]
//       [  0     d_ω I3    0      0   ]
//       [  0       0      I3   a_v I3 ]
//       [  0       0      0    d_v I3 ]
//
// Attitude chain rule at intermediates from the ORIGINAL prior:
//   φ = a_ω ω⁻,  r = Exp_q(φ),  u = q⁻ ⊗ r
//   F_qq  = J_norm(u) * R_mult(r)           (4×4)
//   F_qω  = a_ω * J_norm(u) * L(q⁻) * J_exp(φ)   (4×3)
//
// Evaluation-point contract: the complete F is always evaluated at x_prior.
// Intermediate Jacobians (J_norm at u, J_exp at φ, …) use quantities derived
// from that prior — this is not the same as evaluating F at x_predicted.
//
// No process noise or covariance propagation in this header.

#include "nam_types.hpp"
#include "navigation_model.hpp"

#include <armadillo>

namespace nam
{

// Nonmutating analytical F (13×13). On failure, F_out is left unchanged
// and prior is never modified. Validity matches predict_navigation_state.
bool compute_navigation_transition_jacobian(
  const NavigationState & prior,
  double dt,
  const MotionModelConfig & config,
  arma::mat & F_out);

}  // namespace nam

#endif  // NAM_NAVIGATION_JACOBIANS_HPP
