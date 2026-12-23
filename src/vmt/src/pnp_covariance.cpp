#include "pnp_covariance.hpp"

#include "marker_geometry.hpp"

#include <opencv2/calib3d.hpp>

#include <cmath>
#include <limits>

namespace vmt
{
namespace
{

bool vec3_finite(const cv::Vec3d & v)
{
  return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
}

bool matx86_finite(const cv::Matx<double, 8, 6> & J)
{
  for (int r = 0; r < 8; ++r) {
    for (int c = 0; c < 6; ++c) {
      if (!std::isfinite(J(r, c))) {
        return false;
      }
    }
  }
  return true;
}

bool matx66_finite(const cv::Matx66d & M)
{
  for (int r = 0; r < 6; ++r) {
    for (int c = 0; c < 6; ++c) {
      if (!std::isfinite(M(r, c))) {
        return false;
      }
    }
  }
  return true;
}

cv::Matx66d symmetrize(const cv::Matx66d & M)
{
  return 0.5 * (M + M.t());
}

}  // namespace

PnpCovarianceEstimator::PnpCovarianceEstimator(double singular_value_rel_tol)
: singular_value_rel_tol_(singular_value_rel_tol)
{
}

CovarianceStatus PnpCovarianceEstimator::estimate(
  const PoseCandidate & candidate,
  const CameraCalibration & calibration,
  double marker_side_length,
  const ImageNoiseModel & noise,
  PnpCovarianceResult & result) const
{
  result = PnpCovarianceResult{};

  auto fail = [&](CovarianceStatus st, const std::string & msg) {
    result.status = st;
    result.message = msg;
    result.covariance_valid = false;
    return st;
  };

  if (!std::isfinite(noise.sigma_u_px) || !(noise.sigma_u_px > 0.0)) {
    return fail(CovarianceStatus::InvalidNoise,
      "sigma_u_px must be finite and strictly positive");
  }

  if (!candidate.geometrically_valid) {
    return fail(CovarianceStatus::InvalidPose,
      "pose candidate is not geometrically valid");
  }
  if (!vec3_finite(candidate.rvec) || !vec3_finite(candidate.tvec)) {
    return fail(CovarianceStatus::InvalidPose, "nonfinite rvec/tvec");
  }

  std::string err;
  if (!validate_marker_side_length(marker_side_length, &err)) {
    return fail(CovarianceStatus::InvalidMarkerSize, err);
  }
  if (!validate_camera_calibration(calibration, &err)) {
    return fail(CovarianceStatus::InvalidCalibration, err);
  }

  const std::vector<cv::Point3d> object_points =
    square_marker_object_points_vec(marker_side_length);
  const cv::Mat K = cv::Mat(calibration.K);
  const cv::Mat dist = distortion_coeffs_mat(calibration);

  std::vector<cv::Point2d> projected;
  cv::Mat jacobian_full;
  try {
    cv::projectPoints(
      object_points, candidate.rvec, candidate.tvec, K, dist, projected,
      jacobian_full);
  } catch (const cv::Exception & ex) {
    return fail(CovarianceStatus::JacobianFailure,
      std::string("projectPoints exception: ") + ex.what());
  }

  // OpenCV jacobian: 2N × (10 + nDist). First 6 columns = rvec (3) + tvec (3).
  if (jacobian_full.empty() || jacobian_full.rows != 8 || jacobian_full.cols < 6) {
    return fail(CovarianceStatus::JacobianFailure,
      "unexpected projectPoints jacobian dimensions");
  }
  jacobian_full.convertTo(jacobian_full, CV_64F);

  cv::Matx<double, 8, 6> J;
  for (int r = 0; r < 8; ++r) {
    for (int c = 0; c < 6; ++c) {
      J(r, c) = jacobian_full.at<double>(r, c);
    }
  }
  result.jacobian = J;
  result.jacobian_valid = true;

  if (!matx86_finite(J)) {
    return fail(CovarianceStatus::JacobianFailure, "nonfinite pose jacobian");
  }

  // SVD of J (8×6): J = U * diag(w) * Vt
  cv::Mat J_mat(J);
  cv::Mat w;   // 6×1 singular values (descending)
  cv::Mat u;
  cv::Mat vt;  // 6×6, V^T
  try {
    cv::SVD::compute(J_mat, w, u, vt, cv::SVD::FULL_UV);
  } catch (const cv::Exception & ex) {
    return fail(CovarianceStatus::DecompositionFailure,
      std::string("SVD exception: ") + ex.what());
  }

  if (w.total() < 6 || vt.rows != 6 || vt.cols != 6) {
    return fail(CovarianceStatus::DecompositionFailure,
      "unexpected SVD dimensions");
  }

  double s_max = 0.0;
  for (int i = 0; i < 6; ++i) {
    const double s = w.at<double>(i);
    result.singular_values[static_cast<std::size_t>(i)] = s;
    if (std::isfinite(s) && s > s_max) {
      s_max = s;
    }
  }
  if (!(s_max > 0.0) || !std::isfinite(s_max)) {
    return fail(CovarianceStatus::RankDeficient,
      "all singular values are zero or nonfinite");
  }

  const double floor = singular_value_rel_tol_ * s_max;
  int rank = 0;
  const double s_min_all = result.singular_values[5];
  for (int i = 0; i < 6; ++i) {
    const double s = result.singular_values[static_cast<std::size_t>(i)];
    if (std::isfinite(s) && s > floor) {
      ++rank;
    }
  }
  result.numerical_rank = rank;
  if (std::isfinite(s_min_all) && s_min_all > 0.0) {
    result.condition_number = s_max / s_min_all;
  } else {
    result.condition_number = std::numeric_limits<double>::infinity();
  }

  if (rank < 6) {
    // Do not invent perfect knowledge along null directions (no truncated
    // pseudoinverse with zero variance). Report rank-deficient status.
    result.status = CovarianceStatus::RankDeficient;
    result.message =
      "pose jacobian numerically rank-deficient; covariance not marked valid";
    result.covariance_valid = false;
    return result.status;
  }

  // Σ = σ_u² V diag(1/s_i²) V^T  with V = Vt^T
  const double sigma2 = noise.sigma_u_px * noise.sigma_u_px;
  cv::Mat V = vt.t();  // 6×6
  cv::Mat Winv2 = cv::Mat::zeros(6, 6, CV_64F);
  for (int i = 0; i < 6; ++i) {
    const double s = result.singular_values[static_cast<std::size_t>(i)];
    Winv2.at<double>(i, i) = 1.0 / (s * s);
  }
  cv::Mat Sigma = sigma2 * V * Winv2 * V.t();
  cv::Matx66d cov;
  for (int r = 0; r < 6; ++r) {
    for (int c = 0; c < 6; ++c) {
      cov(r, c) = Sigma.at<double>(r, c);
    }
  }
  cov = symmetrize(cov);

  if (!matx66_finite(cov)) {
    return fail(CovarianceStatus::NonFiniteCovariance,
      "nonfinite covariance matrix");
  }

  result.covariance = cov;
  result.covariance_valid = true;
  result.status = CovarianceStatus::Ok;
  result.message.clear();
  return result.status;
}

}  // namespace vmt
