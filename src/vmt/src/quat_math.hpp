#ifndef VMT_QUAT_MATH_HPP
#define VMT_QUAT_MATH_HPP

// Minimal scalar-first Hamilton quaternion ops for VMT navigation (A4a).
// OpenCV Vec4d only — no Eigen/Armadillo.

#include "nav_types.hpp"

namespace vmt
{

constexpr double kQuatNormEps = 1e-12;
constexpr double kUnitQuatTol = 1e-9;

bool quat_finite(const Quatd & q);

// Normalize; false on nonfinite / near-zero. q_out unchanged on failure.
bool quat_normalize(const Quatd & q_in, Quatd & q_out);

bool quat_is_unit(const Quatd & q, double tol = kUnitQuatTol);

// Flip sign of q so that q · q_ref >= 0 (shortest-path hemisphere).
Quatd quat_align_sign(const Quatd & q, const Quatd & q_ref);

// Hamilton product q1 ⊗ q2  ⇒  R(q1⊗q2) = R(q1) R(q2). Does not normalize.
Quatd quat_multiply(const Quatd & q1, const Quatd & q2);

Quatd quat_conjugate(const Quatd & q);

// Body→world (or camera→body) rotation matrix from unit quaternion.
bool quat_to_rotation_matrix(const Quatd & q, cv::Matx33d & R_out);

// Rotate vector: R(q) * v
bool quat_rotate_vector(const Quatd & q, const Vec3d & v, Vec3d & v_out);

// SLERP from q0 to q1 at alpha ∈ [0,1]. Aligns q1 to q0 hemisphere.
// Returns normalized result; false on invalid inputs.
bool quat_slerp(
  const Quatd & q0, const Quatd & q1, double alpha, Quatd & q_out);

}  // namespace vmt

#endif  // VMT_QUAT_MATH_HPP
