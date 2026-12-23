#include "square_marker_pnp.hpp"

#include "marker_geometry.hpp"

#include <opencv2/calib3d.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

namespace vmt
{
namespace
{

bool corners_finite(const MarkerObservation & obs)
{
  for (const cv::Point2f & p : obs.corners) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) {
      return false;
    }
  }
  return true;
}

double observed_quad_area(const MarkerObservation & obs)
{
  // Shoelace formula (image coords, y down — sign may flip; use absolute).
  double a = 0.0;
  for (int i = 0; i < 4; ++i) {
    const cv::Point2f & p0 = obs.corners[static_cast<std::size_t>(i)];
    const cv::Point2f & p1 = obs.corners[static_cast<std::size_t>((i + 1) % 4)];
    a += static_cast<double>(p0.x) * static_cast<double>(p1.y) -
      static_cast<double>(p1.x) * static_cast<double>(p0.y);
  }
  return 0.5 * std::abs(a);
}

double mean_edge_length_px(const MarkerObservation & obs)
{
  double sum = 0.0;
  for (int i = 0; i < 4; ++i) {
    const cv::Point2f & p0 = obs.corners[static_cast<std::size_t>(i)];
    const cv::Point2f & p1 = obs.corners[static_cast<std::size_t>((i + 1) % 4)];
    const double dx = static_cast<double>(p1.x) - static_cast<double>(p0.x);
    const double dy = static_cast<double>(p1.y) - static_cast<double>(p0.y);
    sum += std::sqrt(dx * dx + dy * dy);
  }
  return sum / 4.0;
}

bool quad_nondegenerate(const MarkerObservation & obs, double * projected_size)
{
  const double area = observed_quad_area(obs);
  const double mean_edge = mean_edge_length_px(obs);
  if (projected_size != nullptr) {
    *projected_size = mean_edge;
  }
  if (!(area > 1.0) || !(mean_edge > 1.0)) {
    return false;
  }
  // Reject near-collinear consecutive edges (cross product near zero).
  for (int i = 0; i < 4; ++i) {
    const cv::Point2f & p0 = obs.corners[static_cast<std::size_t>(i)];
    const cv::Point2f & p1 = obs.corners[static_cast<std::size_t>((i + 1) % 4)];
    const cv::Point2f & p2 = obs.corners[static_cast<std::size_t>((i + 2) % 4)];
    const double e1x = static_cast<double>(p1.x) - static_cast<double>(p0.x);
    const double e1y = static_cast<double>(p1.y) - static_cast<double>(p0.y);
    const double e2x = static_cast<double>(p2.x) - static_cast<double>(p1.x);
    const double e2y = static_cast<double>(p2.y) - static_cast<double>(p1.y);
    const double cross = e1x * e2y - e1y * e2x;
    const double n1 = std::sqrt(e1x * e1x + e1y * e1y);
    const double n2 = std::sqrt(e2x * e2x + e2y * e2y);
    if (!(n1 > 1e-3) || !(n2 > 1e-3)) {
      return false;
    }
    if (std::abs(cross) < 1e-3 * n1 * n2) {
      return false;
    }
  }
  return true;
}

cv::Vec3d mat_to_vec3(const cv::Mat & m)
{
  cv::Mat c;
  m.reshape(1, 3).convertTo(c, CV_64F);
  return cv::Vec3d(c.at<double>(0), c.at<double>(1), c.at<double>(2));
}

bool vec3_finite(const cv::Vec3d & v)
{
  return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
}

bool all_corners_positive_depth(
  const cv::Vec3d & rvec,
  const cv::Vec3d & tvec,
  const std::vector<cv::Point3d> & object_points,
  double min_depth)
{
  cv::Mat R;
  cv::Rodrigues(rvec, R);
  for (const cv::Point3d & p_a : object_points) {
    const cv::Mat p =
      R * (cv::Mat_<double>(3, 1) << p_a.x, p_a.y, p_a.z) +
      (cv::Mat_<double>(3, 1) << tvec[0], tvec[1], tvec[2]);
    const double z = p.at<double>(2);
    if (!std::isfinite(z) || !(z > min_depth)) {
      return false;
    }
  }
  return true;
}

double compute_reprojection_rmse(
  const MarkerObservation & obs,
  const std::vector<cv::Point2d> & projected)
{
  double sum_sq = 0.0;
  for (int i = 0; i < 4; ++i) {
    const cv::Point2f & u = obs.corners[static_cast<std::size_t>(i)];
    const cv::Point2d & v = projected[static_cast<std::size_t>(i)];
    if (!std::isfinite(v.x) || !std::isfinite(v.y)) {
      return std::numeric_limits<double>::quiet_NaN();
    }
    const double dx = static_cast<double>(u.x) - v.x;
    const double dy = static_cast<double>(u.y) - v.y;
    sum_sq += dx * dx + dy * dy;
  }
  return std::sqrt(sum_sq / 4.0);
}

void select_preferred(MarkerPoseResult & result)
{
  result.preferred_valid_index = -1;
  double best = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < result.candidates.size(); ++i) {
    const PoseCandidate & c = result.candidates[i];
    if (!c.geometrically_valid) {
      continue;
    }
    if (c.reprojection_rmse < best) {
      best = c.reprojection_rmse;
      result.preferred_valid_index = static_cast<int>(i);
    }
  }
}

}  // namespace

SquareMarkerPnp::SquareMarkerPnp(const SquareMarkerPnpOptions & options)
: options_(options)
{
}

LocalizeStatus SquareMarkerPnp::localize(
  const MarkerObservation & observation,
  const CameraCalibration & calibration,
  double marker_side_length,
  MarkerPoseResult & result) const
{
  result = MarkerPoseResult{};
  result.marker_id = observation.id;

  std::string err;
  if (!corners_finite(observation)) {
    result.status = LocalizeStatus::InvalidObservation;
    result.message = "nonfinite image corners";
    PoseCandidate bad;
    bad.reject_reason = PoseRejectReason::NonFiniteCorners;
    result.candidates.push_back(bad);
    return result.status;
  }

  double projected_size = 0.0;
  if (!quad_nondegenerate(observation, &projected_size)) {
    result.status = LocalizeStatus::InvalidObservation;
    result.message = "degenerate observed quadrilateral";
    PoseCandidate bad;
    bad.projected_size_px = projected_size;
    bad.reject_reason = PoseRejectReason::DegenerateQuad;
    result.candidates.push_back(bad);
    return result.status;
  }

  if (!validate_marker_side_length(marker_side_length, &err)) {
    result.status = LocalizeStatus::InvalidMarkerSize;
    result.message = err;
    return result.status;
  }

  if (!validate_camera_calibration(calibration, &err)) {
    result.status = LocalizeStatus::InvalidCalibration;
    result.message = err;
    return result.status;
  }

  const std::vector<cv::Point3d> object_points =
    square_marker_object_points_vec(marker_side_length);
  std::vector<cv::Point2d> image_points;
  image_points.reserve(4);
  for (const cv::Point2f & p : observation.corners) {
    image_points.emplace_back(p.x, p.y);
  }

  const cv::Mat K = cv::Mat(calibration.K);
  const cv::Mat dist = distortion_coeffs_mat(calibration);

  std::vector<cv::Mat> rvecs;
  std::vector<cv::Mat> tvecs;
  int n_solutions = 0;
  try {
    n_solutions = cv::solvePnPGeneric(
      object_points, image_points, K, dist, rvecs, tvecs, false,
      cv::SOLVEPNP_IPPE_SQUARE);
  } catch (const cv::Exception & ex) {
    result.status = LocalizeStatus::SolverFailure;
    result.message = std::string("solvePnPGeneric exception: ") + ex.what();
    PoseCandidate bad;
    bad.projected_size_px = projected_size;
    bad.reject_reason = PoseRejectReason::SolverFailure;
    result.candidates.push_back(bad);
    return result.status;
  }

  if (n_solutions <= 0 || rvecs.empty() || tvecs.size() != rvecs.size()) {
    result.status = LocalizeStatus::NoValidCandidates;
    result.message = "solvePnPGeneric returned no solutions";
    return result.status;
  }

  result.candidates.reserve(rvecs.size());
  for (std::size_t i = 0; i < rvecs.size(); ++i) {
    PoseCandidate cand;
    cand.projected_size_px = projected_size;
    cand.rvec = mat_to_vec3(rvecs[i]);
    cand.tvec = mat_to_vec3(tvecs[i]);

    if (!vec3_finite(cand.rvec) || !vec3_finite(cand.tvec)) {
      cand.reject_reason = PoseRejectReason::NonFinitePose;
      result.candidates.push_back(cand);
      continue;
    }

    if (!all_corners_positive_depth(
        cand.rvec, cand.tvec, object_points, options_.min_corner_depth))
    {
      cand.reject_reason = PoseRejectReason::NegativeOrNonPositiveDepth;
      result.candidates.push_back(cand);
      continue;
    }

    std::vector<cv::Point2d> projected;
    try {
      cv::projectPoints(
        object_points, cand.rvec, cand.tvec, K, dist, projected);
    } catch (const cv::Exception &) {
      cand.reject_reason = PoseRejectReason::NonFiniteReprojection;
      result.candidates.push_back(cand);
      continue;
    }

    if (projected.size() != 4) {
      cand.reject_reason = PoseRejectReason::NonFiniteReprojection;
      result.candidates.push_back(cand);
      continue;
    }

    cand.reprojection_rmse = compute_reprojection_rmse(observation, projected);
    if (!std::isfinite(cand.reprojection_rmse)) {
      cand.reject_reason = PoseRejectReason::NonFiniteReprojection;
      result.candidates.push_back(cand);
      continue;
    }

    if (options_.max_reprojection_rmse_px >= 0.0 &&
      cand.reprojection_rmse > options_.max_reprojection_rmse_px)
    {
      cand.reject_reason = PoseRejectReason::ExcessiveReprojectionError;
      result.candidates.push_back(cand);
      continue;
    }

    if (options_.min_projected_size_px >= 0.0 &&
      cand.projected_size_px < options_.min_projected_size_px)
    {
      cand.reject_reason = PoseRejectReason::InsufficientProjectedSize;
      result.candidates.push_back(cand);
      continue;
    }

    cand.geometrically_valid = true;
    cand.reject_reason = PoseRejectReason::None;
    result.candidates.push_back(cand);
  }

  select_preferred(result);

  if (count_valid_candidates(result) == 0) {
    result.status = LocalizeStatus::NoValidCandidates;
    result.message = "no geometrically valid IPPE candidates";
    return result.status;
  }

  result.status = LocalizeStatus::Ok;
  result.message.clear();
  return result.status;
}

void SquareMarkerPnp::localize_all(
  const MarkerObservationList & observations,
  const CameraCalibration & calibration,
  double marker_side_length,
  std::vector<MarkerPoseResult> & results) const
{
  results.clear();
  results.reserve(observations.size());
  for (const MarkerObservation & obs : observations) {
    MarkerPoseResult one;
    localize(obs, calibration, marker_side_length, one);
    results.push_back(std::move(one));
  }
}

}  // namespace vmt
