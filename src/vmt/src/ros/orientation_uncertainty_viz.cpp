#include "ros/orientation_uncertainty_viz.hpp"

#include <cmath>

namespace vmt
{

cv::Matx33d skew_symmetric(const cv::Vec3d & a)
{
  return cv::Matx33d(
    0.0, -a[2], a[1],
    a[2], 0.0, -a[0],
    -a[1], a[0], 0.0);
}

bool directional_axis_uncertainty(
  const cv::Vec3d & a_in,
  const cv::Matx33d & P_tt,
  AxisDirectionalUncertainty & out)
{
  out = AxisDirectionalUncertainty{};
  const double n = cv::norm(a_in);
  if (!(n > 1e-12) || !std::isfinite(n)) {
    out.message = "axis not finite or zero";
    return false;
  }
  const cv::Vec3d a = a_in * (1.0 / n);
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      if (!std::isfinite(P_tt(i, j))) {
        out.message = "P_tt not finite";
        return false;
      }
    }
  }
  const cv::Matx33d S = skew_symmetric(a);
  const cv::Matx33d Sigma = S * P_tt * S.t();
  cv::Mat evals, evecs;
  if (!cv::eigen(cv::Mat(Sigma), evals, evecs) || evals.rows < 3) {
    out.message = "eigen failed";
    return false;
  }
  // OpenCV eigen: eigenvalues descending; eigenvectors as rows.
  // Smallest eigenvalue ≈ 0 along ±a; take the two largest as tangent plane.
  const double l0 = evals.at<double>(0);
  const double l1 = evals.at<double>(1);
  const double l2 = evals.at<double>(2);
  if (!(std::isfinite(l0) && std::isfinite(l1) && std::isfinite(l2))) {
    out.message = "eigenvalues not finite";
    return false;
  }
  if (l0 < -1e-9 || l1 < -1e-9 || l2 < -1e-9) {
    out.message = "Σ_ai not PSD";
    return false;
  }
  out.lambda1 = std::max(0.0, l0);
  out.lambda2 = std::max(0.0, l1);
  out.u1 = cv::Vec3d(
    evecs.at<double>(0, 0), evecs.at<double>(0, 1), evecs.at<double>(0, 2));
  out.u2 = cv::Vec3d(
    evecs.at<double>(1, 0), evecs.at<double>(1, 1), evecs.at<double>(1, 2));
  // Ensure u1,u2 roughly orthogonal to a (project if needed).
  out.u1 = out.u1 - a * out.u1.dot(a);
  out.u2 = out.u2 - a * out.u2.dot(a);
  const double n1 = cv::norm(out.u1);
  const double n2 = cv::norm(out.u2);
  if (n1 > 1e-9) {
    out.u1 *= 1.0 / n1;
  }
  if (n2 > 1e-9) {
    out.u2 *= 1.0 / n2;
  }
  out.ok = true;
  return true;
}

}  // namespace vmt
