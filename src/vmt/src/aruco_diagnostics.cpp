#include "aruco_diagnostics.hpp"

#include <opencv2/aruco.hpp>
#include <opencv2/imgproc.hpp>

#include <cmath>
#include <vector>

namespace vmt
{
namespace
{

bool canvas_ok(const cv::Mat & bgr)
{
  return !bgr.empty() && bgr.type() == CV_8UC3;
}

}  // namespace

bool draw_marker_observations(
  cv::Mat & bgr_inout,
  const MarkerObservationList & observations,
  const cv::Scalar & border_color)
{
  if (!canvas_ok(bgr_inout)) {
    return false;
  }
  if (observations.empty()) {
    return true;
  }

  std::vector<std::vector<cv::Point2f>> corners;
  std::vector<int> ids;
  corners.reserve(observations.size());
  ids.reserve(observations.size());
  for (const MarkerObservation & obs : observations) {
    corners.emplace_back(obs.corners.begin(), obs.corners.end());
    ids.push_back(obs.id);
  }

  cv::aruco::drawDetectedMarkers(bgr_inout, corners, ids, border_color);
  return true;
}

bool draw_rejected_candidates(
  cv::Mat & bgr_inout,
  const std::vector<std::vector<cv::Point2f>> & rejected_corners,
  const cv::Scalar & border_color)
{
  if (!canvas_ok(bgr_inout)) {
    return false;
  }
  if (rejected_corners.empty()) {
    return true;
  }
  cv::aruco::drawDetectedMarkers(
    bgr_inout, rejected_corners, cv::noArray(), border_color);
  return true;
}

bool draw_marker_projection(
  cv::Mat & bgr_inout,
  const MarkerProjectionResult & projection,
  const cv::Scalar & color)
{
  if (!canvas_ok(bgr_inout) || projection.status != ProjectionStatus::Ok) {
    return false;
  }
  std::vector<cv::Point> poly;
  poly.reserve(4);
  for (int i = 0; i < 4; ++i) {
    const cv::Point2d & uv = projection.corners_uv[static_cast<std::size_t>(i)];
    if (!std::isfinite(uv.x) || !std::isfinite(uv.y)) {
      return false;
    }
    poly.emplace_back(
      static_cast<int>(std::lround(uv.x)), static_cast<int>(std::lround(uv.y)));
  }
  for (int i = 0; i < 4; ++i) {
    cv::line(
      bgr_inout, poly[static_cast<std::size_t>(i)],
      poly[static_cast<std::size_t>((i + 1) % 4)], color, 1, cv::LINE_AA);
  }
  const cv::Point c(
    static_cast<int>(std::lround(projection.centre_uv.x)),
    static_cast<int>(std::lround(projection.centre_uv.y)));
  cv::drawMarker(
    bgr_inout, c, color, cv::MARKER_TILTED_CROSS, 12, 1, cv::LINE_AA);
  return true;
}

}  // namespace vmt
