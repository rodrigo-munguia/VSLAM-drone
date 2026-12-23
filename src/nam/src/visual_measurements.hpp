#ifndef NAM_VISUAL_MEASUREMENTS_HPP
#define NAM_VISUAL_MEASUREMENTS_HPP

// Camera pose, world→camera transform, and pinhole projection (NAM-A2b.4).
// Consumes actual payload AHRS navigation state — no aircraft/gimbal inputs.

#include "camera_model.hpp"
#include "nam_types.hpp"

#include <armadillo>

namespace nam
{

enum class ProjectionStatus
{
  ValidInsideImage = 0,
  ValidOutsideImage = 1,
  InvalidDepth = 2,
  InvalidInput = 3,
  InvalidCameraModel = 4,
  OutsideValidDomain = 5,
};

struct CameraPose
{
  arma::mat::fixed<3, 3> R_WC;  // camera→world
  arma::vec::fixed<3> p_WC;     // camera origin in world
};

struct LandmarkProjection
{
  ProjectionStatus status = ProjectionStatus::InvalidInput;
  arma::vec::fixed<3> m_C = arma::vec::fixed<3>(arma::fill::zeros);
  arma::vec::fixed<2> pixel = arma::vec::fixed<2>(arma::fill::zeros);
};

// T_WC = T_WA T_AC: R_WC = R_WA R_AC, p_WC = p_WA + R_WA p_AC
bool compute_camera_pose(
  const NavigationState & nav,
  const CameraModelConfig & model,
  CameraPose & pose_out);

// m_C = R_WC^T (m_W - p_WC)
// Equivalent: R_AC^T (R_WA^T (m_W - p_WA) - p_AC)
bool world_point_to_camera(
  const NavigationState & nav,
  const arma::vec::fixed<3> & m_W,
  const CameraModelConfig & model,
  arma::vec::fixed<3> & m_C_out);

// Native-pixel projection with optional radial distortion (k1,k2).
bool project_camera_point(
  const arma::vec::fixed<3> & m_C,
  const CameraIntrinsics & K,
  double min_depth_m,
  LandmarkProjection & result);

bool project_landmark(
  const NavigationState & nav,
  const arma::vec::fixed<3> & m_W,
  const CameraModelConfig & model,
  LandmarkProjection & result);

inline bool projection_is_geometrically_valid(ProjectionStatus s)
{
  return s == ProjectionStatus::ValidInsideImage ||
         s == ProjectionStatus::ValidOutsideImage;
}

}  // namespace nam

#endif  // NAM_VISUAL_MEASUREMENTS_HPP
