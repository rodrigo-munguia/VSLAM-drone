#ifndef VMT_MARKER_GEOMETRY_HPP
#define VMT_MARKER_GEOMETRY_HPP

// Square marker object points for IPPE Square PnP (VMT-DESIGN-001 §7.2).
// Correspondence: decoded image corner i ↔ object point P_i.

#include <opencv2/core.hpp>

#include <array>
#include <string>
#include <vector>

namespace vmt
{

// Validate physical side length L (metres). Must be finite and > 0.
bool validate_marker_side_length(
  double side_length,
  std::string * error_message = nullptr);

// Object points in marker frame A (origin = geometric centre, +Z out of face):
//   P0 = (-L/2, +L/2, 0)
//   P1 = (+L/2, +L/2, 0)
//   P2 = (+L/2, -L/2, 0)
//   P3 = (-L/2, -L/2, 0)
// L excludes any surrounding white margin.
std::array<cv::Point3d, 4> square_marker_object_points(double side_length);

// Same points as a contiguous vector for OpenCV PnP / projectPoints.
std::vector<cv::Point3d> square_marker_object_points_vec(double side_length);

}  // namespace vmt

#endif  // VMT_MARKER_GEOMETRY_HPP
