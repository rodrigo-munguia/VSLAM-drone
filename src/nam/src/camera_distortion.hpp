#ifndef NAM_CAMERA_DISTORTION_HPP
#define NAM_CAMERA_DISTORTION_HPP

// Two-coefficient Bouguet radial distortion for nam_core (NAM-A3.1a.1).
// OpenCV-independent. Zero skew. Tangential / k3 unsupported (must be zero upstream).
//
// Ideal normalized (x,y):  r2=x²+y²,  d=1+k1 r2+k2 r4,  xd=x d, yd=y d
// J_d evaluated at ideal (x,y); axis-safe (no /r).
// Inverse: safeguarded Newton on f(r)=r+k1 r³+k2 r⁵−rd with bisection fallback.

#include "camera_model.hpp"

#include <armadillo>
#include <cmath>
#include <cstdint>

namespace nam
{

struct RadialDistortion
{
  double k1 = 0.0;
  double k2 = 0.0;
};

enum class DistortionStatus : std::uint8_t
{
  Ok = 0,
  InvalidInput = 1,
  InvalidCalibration = 2,
  OutsideValidDomain = 3,
  IllConditioned = 4,
  NonConvergent = 5,
};

struct DistortionResult2
{
  DistortionStatus status = DistortionStatus::InvalidInput;
  arma::vec::fixed<2> value = arma::vec::fixed<2>(arma::fill::zeros);
  arma::mat::fixed<2, 2> jacobian = arma::mat::fixed<2, 2>(arma::fill::zeros);
  double residual = 0.0;
  int iterations = 0;
};

struct BearingResult
{
  DistortionStatus status = DistortionStatus::InvalidInput;
  // Unnormalized camera bearing [x, y, 1]^T
  arma::vec::fixed<3> bearing = arma::vec::fixed<3>(arma::fill::zeros);
  arma::mat::fixed<3, 2> jacobian_pixel = arma::mat::fixed<3, 2>(arma::fill::zeros);
  double residual_normalized = 0.0;
  int iterations = 0;
};

struct CameraProjectionJacResult
{
  DistortionStatus status = DistortionStatus::InvalidInput;
  arma::vec::fixed<2> pixel = arma::vec::fixed<2>(arma::fill::zeros);
  arma::mat::fixed<2, 3> J_proj = arma::mat::fixed<2, 3>(arma::fill::zeros);
};

inline RadialDistortion radial_from_intrinsics(const CameraIntrinsics & K)
{
  return RadialDistortion{K.distortion_k(0), K.distortion_k(1)};
}

inline bool radial_coeffs_finite(const RadialDistortion & d)
{
  return std::isfinite(d.k1) && std::isfinite(d.k2);
}

// True iff unsupported coeffs (p1,p2,k3) are exactly zero and k1,k2 finite.
bool supported_distortion_coeffs(const CameraIntrinsics & K);

// Calibration-level radial branch (connected to axis). margin on s(r), d(r).
RadialDomain compute_radial_domain(
  const RadialDistortion & dist,
  double conditioning_margin = 1e-3);

// Forward: ideal normalized → distorted normalized (+ optional J_d at ideal).
bool distort_normalized(
  double x,
  double y,
  const RadialDistortion & dist,
  DistortionResult2 & out,
  bool want_jacobian);

// Inverse: distorted normalized → ideal normalized (+ optional J_inv = J_d^{-1}).
bool undistort_normalized(
  double xd,
  double yd,
  const RadialDistortion & dist,
  const RadialDomain & domain,
  DistortionResult2 & out,
  bool want_jacobian,
  int max_iterations = 30,
  double residual_tol = 1e-12);

// Camera-frame point → native pixel + optional J_proj = J_K J_d J_π.
bool project_distorted_with_jacobian(
  const arma::vec::fixed<3> & m_C,
  const CameraIntrinsics & K,
  double min_depth_m,
  const RadialDomain & domain,
  CameraProjectionJacResult & out,
  bool want_jacobian);

// Native pixel → unnormalized bearing (+ optional 3×2 Jac).
bool bearing_from_pixel(
  double u,
  double v,
  const CameraIntrinsics & K,
  const RadialDomain & domain,
  BearingResult & out,
  bool want_jacobian);

}  // namespace nam

#endif  // NAM_CAMERA_DISTORTION_HPP
