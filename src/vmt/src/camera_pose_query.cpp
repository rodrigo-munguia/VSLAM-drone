#include "camera_pose_query.hpp"

namespace vmt
{

CameraPoseQuery::CameraPoseQuery(
  const NavBufferConfig & nav_config,
  const CameraExtrinsics & extrinsics)
: nav_(nav_config)
, extrinsics_(extrinsics)
{
}

void CameraPoseQuery::set_extrinsics(const CameraExtrinsics & extrinsics)
{
  extrinsics_ = extrinsics;
}

NavQueryStatus CameraPoseQuery::query(Timestamp stamp, CameraPose & out) const
{
  VehiclePose vehicle;
  const NavQueryStatus st = nav_.query_vehicle_pose(stamp, vehicle);
  if (st != NavQueryStatus::Ok) {
    return st;
  }
  return compose_camera_pose(vehicle, extrinsics_, out);
}

}  // namespace vmt
