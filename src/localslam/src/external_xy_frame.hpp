#ifndef LOCALSLAM_EXTERNAL_XY_FRAME_HPP_
#define LOCALSLAM_EXTERNAL_XY_FRAME_HPP_

/**
 * A3 — Fixed C1 conversion between normalized external nav XY (N) and
 * LocalSLAM internal navigation XY (L).
 *
 * Contract (normalized external input, geometry_msgs/PointStamped):
 *   - Horizontal metric position in fixed ENU-like axes (Webots/ROS world XY).
 *   - Z ignored (not an altitude observation).
 *   - Absolute or arbitrary-fixed origin; LocalSLAM estimates p_ref^N.
 *   - Independent of UAV heading / yaw_at_home / EKF yaw.
 *
 * Internal public odometry uses D = diag(1,-1,-1). Matching horizontal map:
 *   C = diag(1, -1)
 *   [x_L; y_L] = C [x_N; y_N]
 *
 * Inverse (internal → normalized N):
 *   [x_N; y_N] = C [x_L; y_L]   (C = C^{-1})
 */

#include <cmath>

namespace localslam
{

inline bool external_xy_finite(double x, double y)
{
  return std::isfinite(x) && std::isfinite(y);
}

/** Normalized external N → internal LocalSLAM L. */
inline void external_n_to_internal_l(double x_n, double y_n, double & x_l, double & y_l)
{
  x_l = x_n;
  y_l = -y_n;
}

/** Internal LocalSLAM L → normalized external N. */
inline void internal_l_to_external_n(double x_l, double y_l, double & x_n, double & y_n)
{
  x_n = x_l;
  y_n = -y_l;
}

/**
 * Measurement in internal frame after origin registration:
 *   z_L = p_ref^L + C (p^N - p_ref^N)
 */
inline void external_xy_measurement_internal(
  double x_n, double y_n,
  double ref_n_x, double ref_n_y,
  double ref_l_x, double ref_l_y,
  double & z_x, double & z_y)
{
  double dx_l = 0.0;
  double dy_l = 0.0;
  external_n_to_internal_l(x_n - ref_n_x, y_n - ref_n_y, dx_l, dy_l);
  z_x = ref_l_x + dx_l;
  z_y = ref_l_y + dy_l;
}

}  // namespace localslam

#endif  // LOCALSLAM_EXTERNAL_XY_FRAME_HPP_
