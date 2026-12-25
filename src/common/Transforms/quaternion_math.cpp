#include "quaternion_math.hpp"

namespace common
{
namespace
{

// ∂y/∂q_hat for y = R(q_hat)^T v with unit q_hat = [s,r]:
//   y = (s² - r·r) v + 2 r (r·v) - 2 s (r × v)
bool rotated_vector_unit_jacobian_R_transpose(
  const arma::vec::fixed<4> & q_hat,
  const arma::vec::fixed<3> & v,
  arma::mat::fixed<3, 4> & J_unit)
{
  const double s = q_hat(0);
  const arma::vec::fixed<3> r({q_hat(1), q_hat(2), q_hat(3)});
  const arma::vec::fixed<3> dy_ds = 2.0 * s * v - 2.0 * arma::cross(r, v);
  const double r_dot_v = arma::dot(r, v);
  arma::mat::fixed<3, 3> dy_dr = -2.0 * v * r.t() + 2.0 * r_dot_v * arma::eye(3, 3) +
                                 2.0 * r * v.t() + 2.0 * s * skew3(v);
  J_unit.col(0) = dy_ds;
  J_unit.cols(1, 3) = dy_dr;
  return true;
}

// ∂y/∂q_hat for y = R(q_hat) v with unit q_hat = [s,r]:
//   y = (s² - r·r) v + 2 r (r·v) + 2 s (r × v)
bool rotated_vector_unit_jacobian_R(
  const arma::vec::fixed<4> & q_hat,
  const arma::vec::fixed<3> & v,
  arma::mat::fixed<3, 4> & J_unit)
{
  const double s = q_hat(0);
  const arma::vec::fixed<3> r({q_hat(1), q_hat(2), q_hat(3)});
  const arma::vec::fixed<3> dy_ds = 2.0 * s * v + 2.0 * arma::cross(r, v);
  const double r_dot_v = arma::dot(r, v);
  arma::mat::fixed<3, 3> dy_dr = -2.0 * v * r.t() + 2.0 * r_dot_v * arma::eye(3, 3) +
                                 2.0 * r * v.t() - 2.0 * s * skew3(v);
  J_unit.col(0) = dy_ds;
  J_unit.cols(1, 3) = dy_dr;
  return true;
}

}  // namespace

arma::vec::fixed<4> quat_identity()
{
  arma::vec::fixed<4> q;
  q(0) = 1.0;
  q(1) = 0.0;
  q(2) = 0.0;
  q(3) = 0.0;
  return q;
}

arma::vec::fixed<4> quat_multiply(
  const arma::vec::fixed<4> & q1,
  const arma::vec::fixed<4> & q2)
{
  const double w1 = q1(0), x1 = q1(1), y1 = q1(2), z1 = q1(3);
  const double w2 = q2(0), x2 = q2(1), y2 = q2(2), z2 = q2(3);

  arma::vec::fixed<4> r;
  r(0) = w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2;
  r(1) = w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2;
  r(2) = w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2;
  r(3) = w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2;
  return r;
}

arma::vec::fixed<4> quat_conjugate(const arma::vec::fixed<4> & q)
{
  arma::vec::fixed<4> c;
  c(0) = q(0);
  c(1) = -q(1);
  c(2) = -q(2);
  c(3) = -q(3);
  return c;
}

bool quat_normalize(
  const arma::vec::fixed<4> & q_in,
  arma::vec::fixed<4> & q_out)
{
  if (!is_finite_vec(q_in)) {
    return false;
  }
  const double n = arma::norm(q_in);
  if (!(n >= kQuatNormEps)) {
    return false;
  }
  q_out = q_in / n;
  return true;
}

arma::vec::fixed<4> quat_align_sign(
  const arma::vec::fixed<4> & q,
  const arma::vec::fixed<4> & q_ref)
{
  if (arma::dot(q, q_ref) < 0.0) {
    return -q;
  }
  return q;
}

bool rotation_matrix_body_to_nav(
  const arma::vec::fixed<4> & q_in,
  arma::mat::fixed<3, 3> & R_bn)
{
  arma::vec::fixed<4> q;
  if (!quat_normalize(q_in, q)) {
    return false;
  }

  const double w = q(0), x = q(1), y = q(2), z = q(3);
  const double xx = x * x, yy = y * y, zz = z * z;
  const double xy = x * y, xz = x * z, yz = y * z;
  const double wx = w * x, wy = w * y, wz = w * z;

  R_bn(0, 0) = 1.0 - 2.0 * (yy + zz);
  R_bn(0, 1) = 2.0 * (xy - wz);
  R_bn(0, 2) = 2.0 * (xz + wy);
  R_bn(1, 0) = 2.0 * (xy + wz);
  R_bn(1, 1) = 1.0 - 2.0 * (xx + zz);
  R_bn(1, 2) = 2.0 * (yz - wx);
  R_bn(2, 0) = 2.0 * (xz - wy);
  R_bn(2, 1) = 2.0 * (yz + wx);
  R_bn(2, 2) = 1.0 - 2.0 * (xx + yy);
  return true;
}

bool quat_exp_map(
  const arma::vec::fixed<3> & phi,
  arma::vec::fixed<4> & q_out)
{
  if (!is_finite_vec(phi)) {
    return false;
  }

  const double theta = arma::norm(phi);
  arma::vec::fixed<4> q;

  if (theta < kExpMapSmallAngle) {
    const double th2 = theta * theta;
    q(0) = 1.0 - 0.125 * th2;
    const double s = 0.5 - th2 / 48.0;
    q(1) = s * phi(0);
    q(2) = s * phi(1);
    q(3) = s * phi(2);
  } else {
    const double half = 0.5 * theta;
    q(0) = std::cos(half);
    const double s = std::sin(half) / theta;
    q(1) = s * phi(0);
    q(2) = s * phi(1);
    q(3) = s * phi(2);
  }

  return quat_normalize(q, q_out);
}

bool quat_log_map(
  const arma::vec::fixed<4> & q_in,
  arma::vec::fixed<3> & phi_out)
{
  arma::vec::fixed<4> q;
  if (!quat_normalize(q_in, q)) {
    return false;
  }
  if (q(0) < 0.0) {
    q = -q;
  }

  const arma::vec::fixed<3> r = q.subvec(1, 3);
  const double r_norm = arma::norm(r);
  if (r_norm < kLogMapSmallVector) {
    phi_out = 2.0 * r;
    return true;
  }

  const double theta = 2.0 * std::atan2(r_norm, q(0));
  phi_out = (theta / r_norm) * r;
  return true;
}

bool quat_normalize_jacobian(
  const arma::vec::fixed<4> & q,
  arma::mat::fixed<4, 4> & J_out)
{
  if (!is_finite_vec(q)) {
    return false;
  }
  const double n = arma::norm(q);
  if (!(n >= kQuatNormEps)) {
    return false;
  }

  const arma::vec::fixed<4> u = q / n;
  arma::mat::fixed<4, 4> I4;
  I4.eye();
  J_out = (I4 - u * u.t()) / n;
  return true;
}

arma::mat::fixed<4, 4> quat_left_multiply_matrix(
  const arma::vec::fixed<4> & q)
{
  const double qw = q(0);
  const arma::vec::fixed<3> qv({q(1), q(2), q(3)});
  arma::mat::fixed<3, 3> I3;
  I3.eye();

  arma::mat::fixed<4, 4> L;
  L(0, 0) = qw;
  L(0, 1) = -qv(0);
  L(0, 2) = -qv(1);
  L(0, 3) = -qv(2);
  L(1, 0) = qv(0);
  L(2, 0) = qv(1);
  L(3, 0) = qv(2);
  L.submat(1, 1, 3, 3) = qw * I3 + skew3(qv);
  return L;
}

arma::mat::fixed<4, 4> quat_right_multiply_matrix(
  const arma::vec::fixed<4> & r)
{
  const double rw = r(0);
  const arma::vec::fixed<3> rv({r(1), r(2), r(3)});
  arma::mat::fixed<3, 3> I3;
  I3.eye();

  arma::mat::fixed<4, 4> Rm;
  Rm(0, 0) = rw;
  Rm(0, 1) = -rv(0);
  Rm(0, 2) = -rv(1);
  Rm(0, 3) = -rv(2);
  Rm(1, 0) = rv(0);
  Rm(2, 0) = rv(1);
  Rm(3, 0) = rv(2);
  Rm.submat(1, 1, 3, 3) = rw * I3 - skew3(rv);
  return Rm;
}

bool quat_exp_map_jacobian(
  const arma::vec::fixed<3> & phi,
  arma::mat::fixed<4, 3> & J_out)
{
  if (!is_finite_vec(phi)) {
    return false;
  }

  const double theta = arma::norm(phi);
  arma::vec::fixed<4> q_raw;
  arma::mat::fixed<4, 3> J_raw;
  arma::mat::fixed<3, 3> I3;
  I3.eye();

  if (theta < kExpMapSmallAngle) {
    const double th2 = theta * theta;
    const double s = 0.5 - th2 / 48.0;
    q_raw(0) = 1.0 - 0.125 * th2;
    q_raw(1) = s * phi(0);
    q_raw(2) = s * phi(1);
    q_raw(3) = s * phi(2);

    J_raw.row(0) = -0.25 * phi.t();
    J_raw.rows(1, 3) = s * I3 - (phi * phi.t()) / 24.0;
  } else {
    const double half = 0.5 * theta;
    const double sin_half = std::sin(half);
    const double cos_half = std::cos(half);
    const double s = sin_half / theta;
    const double theta3 = theta * theta * theta;
    const double c = (0.5 * theta * cos_half - sin_half) / theta3;

    q_raw(0) = cos_half;
    q_raw(1) = s * phi(0);
    q_raw(2) = s * phi(1);
    q_raw(3) = s * phi(2);

    J_raw.row(0) = -(sin_half / (2.0 * theta)) * phi.t();
    J_raw.rows(1, 3) = s * I3 + c * (phi * phi.t());
  }

  arma::mat::fixed<4, 4> J_norm;
  if (!quat_normalize_jacobian(q_raw, J_norm)) {
    return false;
  }

  const arma::mat::fixed<4, 3> J = J_norm * J_raw;
  if (!is_finite_mat(J)) {
    return false;
  }
  J_out = J;
  return true;
}

arma::mat::fixed<3, 3> skew3(const arma::vec::fixed<3> & v)
{
  arma::mat::fixed<3, 3> S;
  S(0, 0) = 0.0;
  S(0, 1) = -v(2);
  S(0, 2) = v(1);
  S(1, 0) = v(2);
  S(1, 1) = 0.0;
  S(1, 2) = -v(0);
  S(2, 0) = -v(1);
  S(2, 1) = v(0);
  S(2, 2) = 0.0;
  return S;
}

bool rotation_matrix_to_quaternion(
  const arma::mat::fixed<3, 3> & R_bn,
  arma::vec::fixed<4> & q_out)
{
  if (!is_finite_mat(R_bn)) {
    return false;
  }

  // Shepperd's method for body→nav DCM → scalar-first unit quaternion.
  const double t = R_bn(0, 0) + R_bn(1, 1) + R_bn(2, 2);
  arma::vec::fixed<4> q;
  if (t > 0.0) {
    const double s = 0.5 / std::sqrt(t + 1.0);
    q(0) = 0.25 / s;
    q(1) = (R_bn(2, 1) - R_bn(1, 2)) * s;
    q(2) = (R_bn(0, 2) - R_bn(2, 0)) * s;
    q(3) = (R_bn(1, 0) - R_bn(0, 1)) * s;
  } else if (R_bn(0, 0) > R_bn(1, 1) && R_bn(0, 0) > R_bn(2, 2)) {
    const double s = 2.0 * std::sqrt(1.0 + R_bn(0, 0) - R_bn(1, 1) - R_bn(2, 2));
    q(0) = (R_bn(2, 1) - R_bn(1, 2)) / s;
    q(1) = 0.25 * s;
    q(2) = (R_bn(0, 1) + R_bn(1, 0)) / s;
    q(3) = (R_bn(0, 2) + R_bn(2, 0)) / s;
  } else if (R_bn(1, 1) > R_bn(2, 2)) {
    const double s = 2.0 * std::sqrt(1.0 + R_bn(1, 1) - R_bn(0, 0) - R_bn(2, 2));
    q(0) = (R_bn(0, 2) - R_bn(2, 0)) / s;
    q(1) = (R_bn(0, 1) + R_bn(1, 0)) / s;
    q(2) = 0.25 * s;
    q(3) = (R_bn(1, 2) + R_bn(2, 1)) / s;
  } else {
    const double s = 2.0 * std::sqrt(1.0 + R_bn(2, 2) - R_bn(0, 0) - R_bn(1, 1));
    q(0) = (R_bn(1, 0) - R_bn(0, 1)) / s;
    q(1) = (R_bn(0, 2) + R_bn(2, 0)) / s;
    q(2) = (R_bn(1, 2) + R_bn(2, 1)) / s;
    q(3) = 0.25 * s;
  }

  return quat_normalize(q, q_out);
}

bool rotated_vector_R_transpose_quaternion_jacobian(
  const arma::vec::fixed<4> & q,
  const arma::vec::fixed<3> & v,
  arma::mat::fixed<3, 4> & J_out)
{
  if (!is_finite_vec(q) || !is_finite_vec(v)) {
    return false;
  }
  arma::vec::fixed<4> q_hat;
  if (!quat_normalize(q, q_hat)) {
    return false;
  }
  arma::mat::fixed<3, 4> J_unit;
  if (!rotated_vector_unit_jacobian_R_transpose(q_hat, v, J_unit)) {
    return false;
  }
  arma::mat::fixed<4, 4> J_norm;
  if (!quat_normalize_jacobian(q, J_norm)) {
    return false;
  }
  J_out = J_unit * J_norm;
  return true;
}

bool rotated_vector_R_quaternion_jacobian(
  const arma::vec::fixed<4> & q,
  const arma::vec::fixed<3> & v,
  arma::mat::fixed<3, 4> & J_out)
{
  if (!is_finite_vec(q) || !is_finite_vec(v)) {
    return false;
  }
  arma::vec::fixed<4> q_hat;
  if (!quat_normalize(q, q_hat)) {
    return false;
  }
  arma::mat::fixed<3, 4> J_unit;
  if (!rotated_vector_unit_jacobian_R(q_hat, v, J_unit)) {
    return false;
  }
  arma::mat::fixed<4, 4> J_norm;
  if (!quat_normalize_jacobian(q, J_norm)) {
    return false;
  }
  J_out = J_unit * J_norm;
  return true;
}

}  // namespace common
