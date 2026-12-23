#ifndef VMT_RODRIGUES_QUAT_HPP
#define VMT_RODRIGUES_QUAT_HPP

// OpenCV Rodrigues rvec → scalar-first Hamilton quaternion (VMT-IMPL-A4b).
//
// For θ = ||r||:
//   q(r) = [cos(θ/2); sin(θ/2) r/θ]
// Preserves the continuous local quaternion branch of r (no forced qw ≥ 0).
//
// Analytical Jacobian J_qr = ∂q/∂r ∈ R^{4×3}:
//   a = sin(θ/2)/θ
//   b = (½ θ cos(θ/2) − sin(θ/2))/θ³
//   J_qr = [ −sin(θ/2) rᵀ/(2θ) ;
//            a I₃ + b rrᵀ ]
// At r = 0: J_qr = [ 0₁×₃ ; ½ I₃ ]

#include "nav_types.hpp"

#include <opencv2/core.hpp>

namespace vmt
{

constexpr double kRodriguesSmallAngle = 1e-8;

// Convert Rodrigues vector to unit quaternion. Returns false if nonfinite.
bool rodrigues_to_quat(const Vec3d & rvec, Quatd & q_out);

// Analytical ∂q/∂r (4×3). Uses series near zero. Optionally applies the
// normalization Jacobian Jn = (I − qqᵀ)/||q|| after conversion (recommended).
bool rodrigues_to_quat_jacobian(
  const Vec3d & rvec,
  Quatd & q_out,
  cv::Matx<double, 4, 3> & J_qr_out,
  bool apply_normalize_jacobian = true);

// Left-multiplication matrix L(q) for scalar-first Hamilton product:
//   L(q) p = q ⊗ p
void quat_left_matrix(const Quatd & q, cv::Matx44d & L_out);

}  // namespace vmt

#endif  // VMT_RODRIGUES_QUAT_HPP
