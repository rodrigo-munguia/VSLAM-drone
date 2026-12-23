#include "quat_math.hpp"

#include <cmath>

namespace vmt
{

bool quat_finite(const Quatd & q)
{
  return std::isfinite(q[0]) && std::isfinite(q[1]) && std::isfinite(q[2]) &&
    std::isfinite(q[3]);
}

bool quat_normalize(const Quatd & q_in, Quatd & q_out)
{
  if (!quat_finite(q_in)) {
    return false;
  }
  const double n2 =
    q_in[0] * q_in[0] + q_in[1] * q_in[1] + q_in[2] * q_in[2] + q_in[3] * q_in[3];
  if (!(n2 > kQuatNormEps * kQuatNormEps)) {
    return false;
  }
  const double inv = 1.0 / std::sqrt(n2);
  q_out = Quatd(q_in[0] * inv, q_in[1] * inv, q_in[2] * inv, q_in[3] * inv);
  return true;
}

bool quat_is_unit(const Quatd & q, double tol)
{
  if (!quat_finite(q)) {
    return false;
  }
  const double n = std::sqrt(
    q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
  return std::abs(n - 1.0) <= tol;
}

Quatd quat_align_sign(const Quatd & q, const Quatd & q_ref)
{
  const double dot =
    q[0] * q_ref[0] + q[1] * q_ref[1] + q[2] * q_ref[2] + q[3] * q_ref[3];
  if (dot < 0.0) {
    return Quatd(-q[0], -q[1], -q[2], -q[3]);
  }
  return q;
}

Quatd quat_multiply(const Quatd & q1, const Quatd & q2)
{
  // Hamilton: (w1,v1)⊗(w2,v2) = (w1 w2 − v1·v2, w1 v2 + w2 v1 + v1×v2)
  const double w1 = q1[0];
  const double x1 = q1[1];
  const double y1 = q1[2];
  const double z1 = q1[3];
  const double w2 = q2[0];
  const double x2 = q2[1];
  const double y2 = q2[2];
  const double z2 = q2[3];
  return Quatd(
    w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
    w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
    w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2);
}

Quatd quat_conjugate(const Quatd & q)
{
  return Quatd(q[0], -q[1], -q[2], -q[3]);
}

bool quat_to_rotation_matrix(const Quatd & q, cv::Matx33d & R_out)
{
  Quatd u;
  if (!quat_normalize(q, u)) {
    return false;
  }
  const double w = u[0];
  const double x = u[1];
  const double y = u[2];
  const double z = u[3];
  R_out = cv::Matx33d(
    1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w),
    2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
    2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y));
  return true;
}

bool quat_rotate_vector(const Quatd & q, const Vec3d & v, Vec3d & v_out)
{
  cv::Matx33d R;
  if (!quat_to_rotation_matrix(q, R)) {
    return false;
  }
  const cv::Vec3d vv = R * cv::Vec3d(v[0], v[1], v[2]);
  v_out = Vec3d(vv[0], vv[1], vv[2]);
  return true;
}

bool quat_slerp(
  const Quatd & q0, const Quatd & q1, double alpha, Quatd & q_out)
{
  if (!std::isfinite(alpha) || alpha < 0.0 || alpha > 1.0) {
    return false;
  }
  Quatd a;
  Quatd b_in;
  if (!quat_normalize(q0, a) || !quat_normalize(q1, b_in)) {
    return false;
  }
  Quatd b = quat_align_sign(b_in, a);

  double dot =
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
  dot = std::max(-1.0, std::min(1.0, dot));

  // Near-parallel: linear blend + normalize.
  if (dot > 0.9995) {
    Quatd r(
      a[0] + alpha * (b[0] - a[0]),
      a[1] + alpha * (b[1] - a[1]),
      a[2] + alpha * (b[2] - a[2]),
      a[3] + alpha * (b[3] - a[3]));
    return quat_normalize(r, q_out);
  }

  const double theta = std::acos(dot);
  const double sin_theta = std::sin(theta);
  if (!(std::abs(sin_theta) > 1e-12)) {
    q_out = a;
    return true;
  }
  const double w0 = std::sin((1.0 - alpha) * theta) / sin_theta;
  const double w1 = std::sin(alpha * theta) / sin_theta;
  Quatd r(
    w0 * a[0] + w1 * b[0],
    w0 * a[1] + w1 * b[1],
    w0 * a[2] + w1 * b[2],
    w0 * a[3] + w1 * b[3]);
  return quat_normalize(r, q_out);
}

}  // namespace vmt
