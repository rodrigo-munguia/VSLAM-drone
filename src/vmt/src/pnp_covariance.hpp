#ifndef VMT_PNP_COVARIANCE_HPP
#define VMT_PNP_COVARIANCE_HPP

// Geometry-dependent local PnP pose covariance (VMT-IMPL-A3b).
//
// Native parameterization (rotation-first):
//   ξ = [rx, ry, rz, tx, ty, tz]^T
// Covariance Σ_PnP is 6×6 in these coordinates (Rodrigues + translation).
//
// First-order approximation with isotropic image noise Σ_u = σ_u² I_8:
//   Σ_PnP = σ_u² (J^T J)^{-1}
// computed via SVD of the 8×6 pose Jacobian from projectPoints
// (first six columns: rvec, tvec):
//   J = U diag(d) V^T  ⇒  Σ_PnP = σ_u² V diag(1/d_i²) V^T
//
// Limitations (documented): local linearization about one PnP branch; no
// multimodal / navigation / extrinsic / calibration-error terms; isotropic
// uncorrelated corner noise. Residual DoF for 8 measurements − 6 pose
// parameters = 2 — do not estimate σ_u from a single four-corner residual.

#include "camera_calibration.hpp"
#include "pnp_pose.hpp"

#include <opencv2/core.hpp>

#include <array>
#include <string>

namespace vmt
{

struct ImageNoiseModel
{
  // Scalar image-coordinate std-dev [px]. Provisional synthetic baseline: 0.5.
  // Must be finite and strictly positive. Not estimated from one-shot RMSE.
  double sigma_u_px = 0.5;
};

enum class CovarianceStatus
{
  Ok = 0,
  InvalidPose,
  InvalidCalibration,
  InvalidMarkerSize,
  InvalidNoise,
  JacobianFailure,
  RankDeficient,
  DecompositionFailure,
  NonFiniteCovariance,
};

struct PnpCovarianceResult
{
  CovarianceStatus status = CovarianceStatus::DecompositionFailure;
  std::string message;

  // True only when a full-rank, finite 6×6 covariance is returned.
  bool covariance_valid = false;

  // Σ_PnP for ξ = [rvec; tvec]. Meaningful only if covariance_valid.
  cv::Matx66d covariance = cv::Matx66d::zeros();

  // 8×6 pose Jacobian (rvec then tvec). Filled when projection succeeds.
  cv::Matx<double, 8, 6> jacobian = cv::Matx<double, 8, 6>::zeros();
  bool jacobian_valid = false;

  // SVD diagnostics of J (descending singular values).
  std::array<double, 6> singular_values{{0, 0, 0, 0, 0, 0}};
  int numerical_rank = 0;
  // s_max / s_min among all six singular values (inf if s_min == 0).
  double condition_number = 0.0;
};

class PnpCovarianceEstimator
{
public:
  // Relative singular-value floor for numerical rank: s_i > rel * s_max.
  // Distinguishes numerical rank from operational quality thresholds.
  explicit PnpCovarianceEstimator(double singular_value_rel_tol = 1e-8);

  double singular_value_rel_tol() const { return singular_value_rel_tol_; }

  // Estimate Σ_PnP for one geometrically valid pose candidate.
  // Does not modify the candidate. Geometric validity ≠ covariance validity.
  CovarianceStatus estimate(
    const PoseCandidate & candidate,
    const CameraCalibration & calibration,
    double marker_side_length,
    const ImageNoiseModel & noise,
    PnpCovarianceResult & result) const;

private:
  double singular_value_rel_tol_;
};

}  // namespace vmt

#endif  // VMT_PNP_COVARIANCE_HPP
