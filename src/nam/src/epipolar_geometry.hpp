#ifndef NAM_EPIPOLAR_GEOMETRY_HPP
#define NAM_EPIPOLAR_GEOMETRY_HPP

// Navigation-derived epipolar residual (NAM-QA-A2a).
// Distortion-aware bearings + historical CameraPose; no OpenCV.

#include "visual_measurements.hpp"

#include <armadillo>
#include <cmath>

namespace nam
{

// R_21 = R_WC2ᵀ R_WC1,  t_21 = R_WC2ᵀ (c1 − c2),  E = [t]_× R_21
inline bool essential_from_poses(
  const CameraPose & pose1,
  const CameraPose & pose2,
  arma::mat::fixed<3, 3> & E_out,
  double * baseline_m_out = nullptr)
{
  const arma::mat::fixed<3, 3> R_21 = pose2.R_WC.t() * pose1.R_WC;
  const arma::vec::fixed<3> t_21 = pose2.R_WC.t() * (pose1.p_WC - pose2.p_WC);
  const double baseline = arma::norm(t_21);
  if (baseline_m_out != nullptr) {
    *baseline_m_out = baseline;
  }
  if (!(baseline > 0.0) || !t_21.is_finite() || !R_21.is_finite()) {
    return false;
  }
  arma::mat::fixed<3, 3> tx;
  tx.zeros();
  tx(0, 1) = -t_21(2);
  tx(0, 2) = t_21(1);
  tx(1, 0) = t_21(2);
  tx(1, 2) = -t_21(0);
  tx(2, 0) = -t_21(1);
  tx(2, 1) = t_21(0);
  E_out = tx * R_21;
  return E_out.is_finite();
}

// Camera-frame unit bearings b1, b2. Returns sin(∠(b2, epipolar plane)).
// For small angles this is approximately the angular residual [rad].
inline bool epipolar_sin_residual(
  const arma::vec::fixed<3> & b1_C,
  const arma::vec::fixed<3> & b2_C,
  const arma::mat::fixed<3, 3> & E,
  double & sin_out)
{
  if (!b1_C.is_finite() || !b2_C.is_finite() || !E.is_finite()) {
    return false;
  }
  const arma::vec::fixed<3> n = E * b1_C;
  const double n_norm = arma::norm(n);
  if (!(n_norm > 1e-15)) {
    return false;  // degenerate epipolar (near-zero translation / ill-conditioned)
  }
  sin_out = std::abs(arma::dot(b2_C, n)) / n_norm;
  return std::isfinite(sin_out);
}

}  // namespace nam

#endif  // NAM_EPIPOLAR_GEOMETRY_HPP
