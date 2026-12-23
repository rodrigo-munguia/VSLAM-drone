#include "camera_distortion.hpp"

#include <algorithm>
#include <limits>

namespace nam
{
namespace
{

constexpr double kHugeR2 = 1.0e6;

double radial_scale(double r2, const RadialDistortion & d)
{
  return 1.0 + d.k1 * r2 + d.k2 * r2 * r2;
}

double radial_derivative_s(double r2, const RadialDistortion & d)
{
  // s(r) = 1 + 3 k1 r² + 5 k2 r⁴ = f'(r) for f(r)=r+k1 r³+k2 r⁵
  return 1.0 + 3.0 * d.k1 * r2 + 5.0 * d.k2 * r2 * r2;
}

double f_of_r(double r, double rd, const RadialDistortion & d)
{
  const double r2 = r * r;
  const double r3 = r2 * r;
  const double r5 = r3 * r2;
  return r + d.k1 * r3 + d.k2 * r5 - rd;
}

double fp_of_r(double r, const RadialDistortion & d)
{
  return radial_derivative_s(r * r, d);
}

// Smallest positive t where poly a0 + a1 t + a2 t² = 0, or +inf if none.
double first_positive_quadratic_root(double a0, double a1, double a2)
{
  // a2 t² + a1 t + a0 = 0
  if (std::abs(a2) < 1e-18) {
    if (std::abs(a1) < 1e-18) {
      return std::numeric_limits<double>::infinity();
    }
    const double t = -a0 / a1;
    return (t > 0.0 && std::isfinite(t)) ? t : std::numeric_limits<double>::infinity();
  }
  const double disc = a1 * a1 - 4.0 * a2 * a0;
  if (!(disc >= 0.0) || !std::isfinite(disc)) {
    return std::numeric_limits<double>::infinity();
  }
  const double s = std::sqrt(disc);
  const double t1 = (-a1 - s) / (2.0 * a2);
  const double t2 = (-a1 + s) / (2.0 * a2);
  double best = std::numeric_limits<double>::infinity();
  for (double t : {t1, t2}) {
    if (t > 0.0 && std::isfinite(t) && t < best) {
      best = t;
    }
  }
  return best;
}

bool invert_Jd(
  const arma::mat::fixed<2, 2> & Jd,
  arma::mat::fixed<2, 2> & Jinv,
  double det_eps)
{
  const double det = Jd(0, 0) * Jd(1, 1) - Jd(0, 1) * Jd(1, 0);
  if (!std::isfinite(det) || std::abs(det) < det_eps) {
    return false;
  }
  const double inv_det = 1.0 / det;
  Jinv(0, 0) = Jd(1, 1) * inv_det;
  Jinv(0, 1) = -Jd(0, 1) * inv_det;
  Jinv(1, 0) = -Jd(1, 0) * inv_det;
  Jinv(1, 1) = Jd(0, 0) * inv_det;
  return true;
}

}  // namespace

bool supported_distortion_coeffs(const CameraIntrinsics & K)
{
  if (!std::isfinite(K.distortion_k(0)) || !std::isfinite(K.distortion_k(1))) {
    return false;
  }
  for (arma::uword i = 2; i < 5; ++i) {
    if (!std::isfinite(K.distortion_k(i)) || std::abs(K.distortion_k(i)) > 0.0) {
      return false;
    }
  }
  return true;
}

RadialDomain compute_radial_domain(
  const RadialDistortion & dist,
  double conditioning_margin)
{
  RadialDomain out;
  if (!radial_coeffs_finite(dist) || !(conditioning_margin > 0.0)) {
    return out;
  }
  // d(t)=1+k1 t+k2 t² > margin  →  k2 t² + k1 t + (1-margin) > 0 on [0,t*)
  // First root of d(t)-margin=0 or s(t)-margin=0 limits the axis-connected branch.
  const double td = first_positive_quadratic_root(
    1.0 - conditioning_margin, dist.k1, dist.k2);
  const double ts = first_positive_quadratic_root(
    1.0 - conditioning_margin, 3.0 * dist.k1, 5.0 * dist.k2);
  double tmax = std::min(td, ts);
  if (!std::isfinite(tmax) || tmax <= 0.0) {
    tmax = kHugeR2;
  }
  // Shrink slightly so s,d stay strictly above margin interior.
  tmax = std::max(0.0, tmax * (1.0 - 1e-9));
  if (!(tmax > 0.0)) {
    return out;
  }
  // Verify midpoint positivity.
  const double t_check = 0.5 * tmax;
  if (!(radial_scale(t_check, dist) > conditioning_margin) ||
      !(radial_derivative_s(t_check, dist) > conditioning_margin)) {
    return out;
  }
  out.max_ideal_r2 = tmax;
  const double r_max = std::sqrt(tmax);
  out.max_distorted_r = r_max * radial_scale(tmax, dist);
  if (!(out.max_distorted_r > 0.0) || !std::isfinite(out.max_distorted_r)) {
    return out;
  }
  out.valid = true;
  return out;
}

bool distort_normalized(
  double x,
  double y,
  const RadialDistortion & dist,
  DistortionResult2 & out,
  bool want_jacobian)
{
  out = DistortionResult2{};
  if (!radial_coeffs_finite(dist) || !std::isfinite(x) || !std::isfinite(y)) {
    out.status = DistortionStatus::InvalidInput;
    return false;
  }
  const double r2 = x * x + y * y;
  const double d = radial_scale(r2, dist);
  if (!std::isfinite(d)) {
    out.status = DistortionStatus::InvalidInput;
    return false;
  }
  out.value(0) = x * d;
  out.value(1) = y * d;
  if (!std::isfinite(out.value(0)) || !std::isfinite(out.value(1))) {
    out.status = DistortionStatus::InvalidInput;
    return false;
  }
  if (want_jacobian) {
    // g = k1 + 2 k2 r2; J_d axis-safe polynomial form
    const double g = dist.k1 + 2.0 * dist.k2 * r2;
    out.jacobian(0, 0) = d + 2.0 * x * x * g;
    out.jacobian(0, 1) = 2.0 * x * y * g;
    out.jacobian(1, 0) = 2.0 * x * y * g;
    out.jacobian(1, 1) = d + 2.0 * y * y * g;
  }
  out.status = DistortionStatus::Ok;
  return true;
}

bool undistort_normalized(
  double xd,
  double yd,
  const RadialDistortion & dist,
  const RadialDomain & domain,
  DistortionResult2 & out,
  bool want_jacobian,
  int max_iterations,
  double residual_tol)
{
  out = DistortionResult2{};
  if (!radial_coeffs_finite(dist) || !std::isfinite(xd) || !std::isfinite(yd) ||
      !(max_iterations > 0) || !(residual_tol > 0.0)) {
    out.status = DistortionStatus::InvalidInput;
    return false;
  }
  if (!domain.valid) {
    out.status = DistortionStatus::InvalidCalibration;
    return false;
  }

  const double rd = std::hypot(xd, yd);
  if (!std::isfinite(rd)) {
    out.status = DistortionStatus::InvalidInput;
    return false;
  }
  if (rd == 0.0) {
    out.value.zeros();
    if (want_jacobian) {
      out.jacobian = arma::eye(2, 2);  // J_d(0)=I → J_inv=I
    }
    out.status = DistortionStatus::Ok;
    out.residual = 0.0;
    out.iterations = 0;
    return true;
  }
  if (!(rd <= domain.max_distorted_r * (1.0 + 1e-12))) {
    out.status = DistortionStatus::OutsideValidDomain;
    return false;
  }

  const double r_hi = std::sqrt(domain.max_ideal_r2);
  double lo = 0.0;
  double hi = r_hi;
  // Ensure bracket: f(0)=-rd < 0, f(hi)= r_hi*d - rd should be >= 0 on admitted branch.
  if (!(f_of_r(hi, rd, dist) >= -1e-14 * std::max(1.0, rd))) {
    out.status = DistortionStatus::OutsideValidDomain;
    return false;
  }

  double r = std::min(rd, hi);  // initial guess
  int it = 0;
  for (; it < max_iterations; ++it) {
    const double f = f_of_r(r, rd, dist);
    const double fp = fp_of_r(r, dist);
    if (!std::isfinite(f) || !std::isfinite(fp)) {
      out.status = DistortionStatus::NonConvergent;
      out.iterations = it + 1;
      return false;
    }
    if (std::abs(f) <= residual_tol * std::max(1.0, rd)) {
      break;
    }
    bool took_newton = false;
    if (std::abs(fp) > 1e-14) {
      const double r_new = r - f / fp;
      if (std::isfinite(r_new) && r_new >= lo && r_new <= hi) {
        // Maintain bracket using sign of f
        if (f > 0.0) {
          hi = r;
        } else {
          lo = r;
        }
        r = r_new;
        took_newton = true;
      }
    }
    if (!took_newton) {
      if (f > 0.0) {
        hi = r;
      } else {
        lo = r;
      }
      r = 0.5 * (lo + hi);
    }
    if (!(hi - lo > 0.0) || !std::isfinite(r)) {
      out.status = DistortionStatus::NonConvergent;
      out.iterations = it + 1;
      return false;
    }
  }
  out.iterations = it + (it < max_iterations ? 0 : 0);
  if (it >= max_iterations) {
    // Final residual check still required
  }
  const double f_final = f_of_r(r, rd, dist);
  out.residual = std::abs(f_final);
  if (!(out.residual <= residual_tol * std::max(1.0, rd)) || !(r >= 0.0) ||
      !(r * r <= domain.max_ideal_r2 * (1.0 + 1e-12))) {
    out.status = DistortionStatus::NonConvergent;
    return false;
  }
  if (!(fp_of_r(r, dist) > 1e-6) || !(radial_scale(r * r, dist) > 1e-6)) {
    out.status = DistortionStatus::IllConditioned;
    return false;
  }

  const double scale = r / rd;
  out.value(0) = xd * scale;
  out.value(1) = yd * scale;
  if (!std::isfinite(out.value(0)) || !std::isfinite(out.value(1))) {
    out.status = DistortionStatus::NonConvergent;
    return false;
  }

  // Round-trip residual in normalized coords
  DistortionResult2 fwd;
  if (!distort_normalized(out.value(0), out.value(1), dist, fwd, want_jacobian) ||
      fwd.status != DistortionStatus::Ok) {
    out.status = DistortionStatus::NonConvergent;
    return false;
  }
  const double rt = std::hypot(fwd.value(0) - xd, fwd.value(1) - yd);
  out.residual = rt;
  if (!(rt <= residual_tol * 10.0 * std::max(1.0, rd))) {
    out.status = DistortionStatus::NonConvergent;
    return false;
  }

  if (want_jacobian) {
    if (!invert_Jd(fwd.jacobian, out.jacobian, 1e-14)) {
      out.status = DistortionStatus::IllConditioned;
      return false;
    }
  }
  out.status = DistortionStatus::Ok;
  out.iterations = std::max(1, it);
  return true;
}

bool project_distorted_with_jacobian(
  const arma::vec::fixed<3> & m_C,
  const CameraIntrinsics & K,
  double min_depth_m,
  const RadialDomain & domain,
  CameraProjectionJacResult & out,
  bool want_jacobian)
{
  out = CameraProjectionJacResult{};
  if (!is_finite_vec(m_C) || !(min_depth_m > 0.0) || !std::isfinite(min_depth_m) ||
      !(K.fx > 0.0) || !(K.fy > 0.0) || K.width <= 0 || K.height <= 0 ||
      !supported_distortion_coeffs(K)) {
    out.status = DistortionStatus::InvalidInput;
    return false;
  }
  if (!domain.valid) {
    out.status = DistortionStatus::InvalidCalibration;
    return false;
  }
  const double Z = m_C(2);
  if (!(Z > min_depth_m) || !std::isfinite(Z)) {
    out.status = DistortionStatus::InvalidInput;
    return false;
  }
  const double inv_Z = 1.0 / Z;
  const double x = m_C(0) * inv_Z;
  const double y = m_C(1) * inv_Z;
  if (!std::isfinite(x) || !std::isfinite(y)) {
    out.status = DistortionStatus::InvalidInput;
    return false;
  }
  const double r2 = x * x + y * y;
  if (!(r2 <= domain.max_ideal_r2 * (1.0 + 1e-12))) {
    out.status = DistortionStatus::OutsideValidDomain;
    return false;
  }

  const RadialDistortion dist = radial_from_intrinsics(K);
  DistortionResult2 dres;
  if (!distort_normalized(x, y, dist, dres, want_jacobian) || dres.status != DistortionStatus::Ok) {
    out.status = DistortionStatus::InvalidInput;
    return false;
  }
  const double u = K.fx * dres.value(0) + K.cx;
  const double v = K.fy * dres.value(1) + K.cy;
  if (!std::isfinite(u) || !std::isfinite(v)) {
    out.status = DistortionStatus::InvalidInput;
    return false;
  }
  out.pixel = arma::vec::fixed<2>({u, v});
  if (want_jacobian) {
    arma::mat::fixed<2, 3> J_persp;
    J_persp.zeros();
    const double inv_Z2 = inv_Z * inv_Z;
    J_persp(0, 0) = inv_Z;
    J_persp(0, 2) = -m_C(0) * inv_Z2;
    J_persp(1, 1) = inv_Z;
    J_persp(1, 2) = -m_C(1) * inv_Z2;
    arma::mat::fixed<2, 2> J_intr = arma::diagmat(arma::vec::fixed<2>({K.fx, K.fy}));
    out.J_proj = J_intr * dres.jacobian * J_persp;
  }
  out.status = DistortionStatus::Ok;
  return true;
}

bool bearing_from_pixel(
  double u,
  double v,
  const CameraIntrinsics & K,
  const RadialDomain & domain,
  BearingResult & out,
  bool want_jacobian)
{
  out = BearingResult{};
  if (!(K.fx > 0.0) || !(K.fy > 0.0) || !std::isfinite(u) || !std::isfinite(v) ||
      !supported_distortion_coeffs(K)) {
    out.status = DistortionStatus::InvalidInput;
    return false;
  }
  const double xd = (u - K.cx) / K.fx;
  const double yd = (v - K.cy) / K.fy;
  DistortionResult2 inv;
  if (!undistort_normalized(
        xd, yd, radial_from_intrinsics(K), domain, inv, want_jacobian)) {
    out.status = inv.status;
    out.iterations = inv.iterations;
    out.residual_normalized = inv.residual;
    return false;
  }
  out.bearing = arma::vec::fixed<3>({inv.value(0), inv.value(1), 1.0});
  out.residual_normalized = inv.residual;
  out.iterations = inv.iterations;
  if (want_jacobian) {
    arma::mat::fixed<2, 2> Jpix = arma::diagmat(arma::vec::fixed<2>({1.0 / K.fx, 1.0 / K.fy}));
    const arma::mat::fixed<2, 2> Jxy = inv.jacobian * Jpix;
    out.jacobian_pixel.zeros();
    out.jacobian_pixel.rows(0, 1) = Jxy;
  }
  out.status = DistortionStatus::Ok;
  return true;
}

}  // namespace nam
