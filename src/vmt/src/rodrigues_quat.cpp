#include "rodrigues_quat.hpp"

#include "quat_math.hpp"

#include <cmath>

namespace vmt
{
namespace
{

bool rvec_finite(const Vec3d & r)
{
  return std::isfinite(r[0]) && std::isfinite(r[1]) && std::isfinite(r[2]);
}

}  // namespace

bool rodrigues_to_quat(const Vec3d & rvec, Quatd & q_out)
{
  cv::Matx<double, 4, 3> J_unused;
  return rodrigues_to_quat_jacobian(rvec, q_out, J_unused, true);
}

bool rodrigues_to_quat_jacobian(
  const Vec3d & rvec,
  Quatd & q_out,
  cv::Matx<double, 4, 3> & J_qr_out,
  bool apply_normalize_jacobian)
{
  if (!rvec_finite(rvec)) {
    return false;
  }

  const double theta2 =
    rvec[0] * rvec[0] + rvec[1] * rvec[1] + rvec[2] * rvec[2];
  const double theta = std::sqrt(theta2);

  Quatd q_raw;
  cv::Matx<double, 4, 3> J_raw;

  if (theta < kRodriguesSmallAngle) {
    // Series: cos(θ/2) ≈ 1 − θ²/8, a = sin(θ/2)/θ ≈ 1/2 − θ²/48,
    // b → −1/24. At r = 0 this recovers J = [0; ½ I].
    const double qw = 1.0 - theta2 / 8.0;
    const double a = 0.5 - theta2 / 48.0;
    const double b = -1.0 / 24.0;
    q_raw = Quatd(qw, a * rvec[0], a * rvec[1], a * rvec[2]);

    J_raw = cv::Matx<double, 4, 3>::zeros();
    // ∂qw/∂r ≈ −rᵀ/4
    J_raw(0, 0) = -0.25 * rvec[0];
    J_raw(0, 1) = -0.25 * rvec[1];
    J_raw(0, 2) = -0.25 * rvec[2];
    for (int i = 0; i < 3; ++i) {
      for (int j = 0; j < 3; ++j) {
        J_raw(i + 1, j) = b * rvec[i] * rvec[j];
      }
      J_raw(i + 1, i) += a;
    }
  } else {
    const double half = 0.5 * theta;
    const double s = std::sin(half);
    const double c = std::cos(half);
    const double inv_theta = 1.0 / theta;
    const double a = s * inv_theta;
    // b = (0.5 θ cos(θ/2) − sin(θ/2)) / θ³
    const double b = (half * c - s) / (theta2 * theta);

    q_raw = Quatd(
      c,
      a * rvec[0],
      a * rvec[1],
      a * rvec[2]);

    // Row 0: −sin(θ/2) rᵀ / (2θ)
    const double row0_scale = -s / (2.0 * theta);
    J_raw(0, 0) = row0_scale * rvec[0];
    J_raw(0, 1) = row0_scale * rvec[1];
    J_raw(0, 2) = row0_scale * rvec[2];

    // Rows 1–3: a I + b r rᵀ
    for (int i = 0; i < 3; ++i) {
      for (int j = 0; j < 3; ++j) {
        J_raw(i + 1, j) = b * rvec[i] * rvec[j];
      }
      J_raw(i + 1, i) += a;
    }
  }

  Quatd q_unit;
  if (!quat_normalize(q_raw, q_unit)) {
    return false;
  }
  q_out = q_unit;

  if (!apply_normalize_jacobian) {
    J_qr_out = J_raw;
    return true;
  }

  // Jn = (I₄ − q̂ q̂ᵀ) / ||q_raw||  evaluated then applied to J_raw.
  const double n = std::sqrt(
    q_raw[0] * q_raw[0] + q_raw[1] * q_raw[1] + q_raw[2] * q_raw[2] +
    q_raw[3] * q_raw[3]);
  if (!(n > kQuatNormEps)) {
    return false;
  }
  cv::Matx44d Jn = cv::Matx44d::eye() * (1.0 / n);
  for (int i = 0; i < 4; ++i) {
    for (int j = 0; j < 4; ++j) {
      Jn(i, j) -= (q_unit[i] * q_unit[j]) / n;
    }
  }
  // J_qr = Jn * J_raw  (4×4)(4×3)
  J_qr_out = Jn * J_raw;
  return true;
}

void quat_left_matrix(const Quatd & q, cv::Matx44d & L_out)
{
  const double qw = q[0];
  const double qx = q[1];
  const double qy = q[2];
  const double qz = q[3];
  L_out = cv::Matx44d(
    qw, -qx, -qy, -qz,
    qx, qw, -qz, qy,
    qy, qz, qw, -qx,
    qz, -qy, qx, qw);
}

}  // namespace vmt
