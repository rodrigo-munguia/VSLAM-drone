#ifndef NAM_COVARIANCE_MATH_HPP
#define NAM_COVARIANCE_MATH_HPP

// Direct-state quaternion normalization of a navigation (or augmented) state
// and first-order covariance transformation (NAM-A2a.1).
//
// For g(q) = q/||q|| with J_q = ∂g/∂q at the original quaternion:
//   P_qq' = J_q P_qq J_qᵀ
//   P_qr' = J_q P_qr
//   P_rq' = (P_qr')ᵀ
//   P_rr' = P_rr
// where r is the remainder of the state after the quaternion prefix.
//
// Compatible with future landmark blocks after the 13-D navigation prefix.
// Positive-semidefinite (rank-deficient along the quaternion radial direction)
// is expected; no diagonal regularization is applied.

#include "nam_types.hpp"
#include "quaternion_math.hpp"

#include <armadillo>

namespace nam
{

// Normalize quaternion components of x (indices 0–3) and transform P.
// Requires x.n_elem >= 4 and P square with matching dimension.
// On failure, x and P are left unchanged.
bool normalize_quaternion_state_covariance(arma::vec & x, arma::mat & P);

}  // namespace nam

#endif  // NAM_COVARIANCE_MATH_HPP
