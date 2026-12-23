#ifndef NAM_VISUAL_JACOBIANS_HPP
#define NAM_VISUAL_JACOBIANS_HPP

// Analytical visual measurement Jacobians (NAM-A2b.4).
//
// Chain: d_W = m_W - p_WA, y_A = R(q)^T d_W, m_C = R_AC^T (y_A - p_AC),
//        h = pi(m_C).
// H_R = [H_q (2×4), 0 (2×3), H_p (2×3), 0 (2×3)]
// H_m = J_pi R_AC^T R_WA^T
// H_p = -H_m

#include "camera_model.hpp"
#include "nam_types.hpp"
#include "visual_measurements.hpp"

#include <armadillo>

namespace nam
{

struct LandmarkProjectionJacobians
{
  ProjectionStatus status = ProjectionStatus::InvalidInput;
  arma::vec::fixed<2> pixel = arma::vec::fixed<2>(arma::fill::zeros);
  arma::vec::fixed<3> m_C = arma::vec::fixed<3>(arma::fill::zeros);
  arma::mat::fixed<2, 3> J_pi;   // ∂h/∂m_C
  arma::mat::fixed<3, 4> J_rot;  // ∂(R(q)^T d_W)/∂q  (includes J_norm)
  arma::mat::fixed<2, 4> H_q;
  arma::mat::fixed<2, 3> H_p;
  arma::mat::fixed<2, 3> H_m;
  arma::mat H_R;  // 2×13
};

// Camera projection Jacobian ∂[u,v]/∂m_C including radial distortion (k1,k2).
// Zero distortion recovers the classical pinhole Jacobian. Requires Z > 0.
bool pinhole_projection_jacobian(
  const arma::vec::fixed<3> & m_C,
  const CameraIntrinsics & K,
  arma::mat::fixed<2, 3> & J_pi_out);

// ∂[R(normalize(q))^T d]/∂q at original q (includes normalize Jacobian).
bool rotated_vector_quaternion_jacobian(
  const arma::vec::fixed<4> & q,
  const arma::vec::fixed<3> & d_W,
  arma::mat::fixed<3, 4> & J_rot_out);

bool compute_landmark_projection_jacobians(
  const NavigationState & nav,
  const arma::vec::fixed<3> & m_W,
  const CameraModelConfig & model,
  LandmarkProjectionJacobians & out);

}  // namespace nam

#endif  // NAM_VISUAL_JACOBIANS_HPP
