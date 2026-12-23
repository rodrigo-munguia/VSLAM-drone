#include "marker_geometry.hpp"

#include <cmath>

namespace vmt
{

bool validate_marker_side_length(
  double side_length,
  std::string * error_message)
{
  if (!std::isfinite(side_length) || !(side_length > 0.0)) {
    if (error_message != nullptr) {
      *error_message = "marker side length must be finite and positive";
    }
    return false;
  }
  if (error_message != nullptr) {
    error_message->clear();
  }
  return true;
}

std::array<cv::Point3d, 4> square_marker_object_points(double side_length)
{
  const double h = 0.5 * side_length;
  return {
    cv::Point3d(-h, h, 0.0),
    cv::Point3d(h, h, 0.0),
    cv::Point3d(h, -h, 0.0),
    cv::Point3d(-h, -h, 0.0),
  };
}

std::vector<cv::Point3d> square_marker_object_points_vec(double side_length)
{
  const auto pts = square_marker_object_points(side_length);
  return {pts[0], pts[1], pts[2], pts[3]};
}

}  // namespace vmt
