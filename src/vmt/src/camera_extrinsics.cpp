#include "camera_extrinsics.hpp"

#include <cmath>

namespace vmt
{

bool validate_camera_extrinsics(
  const CameraExtrinsics & extrinsics,
  std::string * error_message)
{
  auto fail = [&](const char * msg) {
    if (error_message != nullptr) {
      *error_message = msg;
    }
    return false;
  };

  if (!std::isfinite(extrinsics.p_BC[0]) ||
    !std::isfinite(extrinsics.p_BC[1]) ||
    !std::isfinite(extrinsics.p_BC[2]))
  {
    return fail("nonfinite camera translation p_BC");
  }
  Quatd u;
  if (!quat_normalize(extrinsics.q_BC, u)) {
    return fail("invalid camera orientation q_BC");
  }
  if (error_message != nullptr) {
    error_message->clear();
  }
  return true;
}

NavQueryStatus compose_camera_pose(
  const VehiclePose & vehicle,
  const CameraExtrinsics & extrinsics,
  CameraPose & camera_out)
{
  if (!timestamp_in_domain(vehicle.stamp)) {
    return NavQueryStatus::InvalidTimestamp;
  }
  if (!std::isfinite(vehicle.p_MB[0]) || !std::isfinite(vehicle.p_MB[1]) ||
    !std::isfinite(vehicle.p_MB[2]))
  {
    return NavQueryStatus::InvalidSample;
  }
  Quatd q_MB;
  if (!quat_normalize(vehicle.q_MB, q_MB)) {
    return NavQueryStatus::InvalidSample;
  }
  if (!validate_camera_extrinsics(extrinsics)) {
    return NavQueryStatus::InvalidExtrinsics;
  }
  Quatd q_BC;
  if (!quat_normalize(extrinsics.q_BC, q_BC)) {
    return NavQueryStatus::InvalidExtrinsics;
  }

  Vec3d Rp;
  if (!quat_rotate_vector(q_MB, extrinsics.p_BC, Rp)) {
    return NavQueryStatus::InvalidSample;
  }

  camera_out.stamp = vehicle.stamp;
  camera_out.p_MC = Vec3d(
    vehicle.p_MB[0] + Rp[0],
    vehicle.p_MB[1] + Rp[1],
    vehicle.p_MB[2] + Rp[2]);
  camera_out.q_MC = quat_multiply(q_MB, q_BC);
  Quatd qn;
  if (!quat_normalize(camera_out.q_MC, qn)) {
    return NavQueryStatus::InvalidSample;
  }
  camera_out.q_MC = qn;
  return NavQueryStatus::Ok;
}

}  // namespace vmt
