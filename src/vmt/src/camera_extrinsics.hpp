#ifndef VMT_CAMERA_EXTRINSICS_HPP
#define VMT_CAMERA_EXTRINSICS_HPP

// Rigid camera-to-body transform T_BC (VMT-IMPL-A4a).
//
// Convention: T_BC maps camera optical coordinates into vehicle body:
//   p_B = R(q_BC) * p_C + p_BC
// q_BC is camera → body (scalar-first). p_BC is camera origin in body.
// No gimbal model; static configurable rigid transform.

#include "nav_types.hpp"
#include "quat_math.hpp"

#include <string>

namespace vmt
{

struct CameraExtrinsics
{
  Vec3d p_BC = Vec3d(0, 0, 0);       // camera origin in body [m]
  Quatd q_BC = quat_identity();      // camera → body
};

bool validate_camera_extrinsics(
  const CameraExtrinsics & extrinsics,
  std::string * error_message = nullptr);

// Compose T_MC = T_MB ∘ T_BC:
//   p_MC = p_MB + R(q_MB) p_BC
//   q_MC = q_MB ⊗ q_BC
NavQueryStatus compose_camera_pose(
  const VehiclePose & vehicle,
  const CameraExtrinsics & extrinsics,
  CameraPose & camera_out);

}  // namespace vmt

#endif  // VMT_CAMERA_EXTRINSICS_HPP
