#ifndef VMT_NAV_TYPES_HPP
#define VMT_NAV_TYPES_HPP

// ROS-independent navigation types (VMT-IMPL-A4a).
//
// Internal conventions (Established for VMT development):
//   Navigation / map frame M: ENU (metres)
//   Vehicle body frame B: FLU (forward-left-up)
//   Camera optical frame C: OpenCV/ROS optical (z forward, x right, y down)
//   Quaternion: scalar-first Hamilton [qw, qx, qy, qz]
//   q_MB maps body → map:  v_M = R(q_MB) * v_B
//   q_BC maps camera → body: v_B = R(q_BC) * v_C
//
// PX4 NED/FRD and LocalSLAM internal D-flip axes are adapter concerns.

#include "nav_timestamp.hpp"

#include <opencv2/core.hpp>

namespace vmt
{

using Vec3d = cv::Vec3d;
using Quatd = cv::Vec4d;  // [qw, qx, qy, qz]

inline Quatd quat_identity()
{
  return Quatd(1.0, 0.0, 0.0, 0.0);
}

struct TimestampedPosition
{
  Timestamp stamp = 0;
  Vec3d p_M = Vec3d(0, 0, 0);  // position in navigation/map ENU
};

struct TimestampedAttitude
{
  Timestamp stamp = 0;
  Quatd q_MB = quat_identity();  // body → map
};

struct VehiclePose
{
  Timestamp stamp = 0;
  Vec3d p_MB = Vec3d(0, 0, 0);   // body origin in map
  Quatd q_MB = quat_identity();  // body → map
};

struct CameraPose
{
  Timestamp stamp = 0;
  Vec3d p_MC = Vec3d(0, 0, 0);   // camera origin in map
  Quatd q_MC = quat_identity();  // camera → map
};

enum class NavQueryStatus
{
  Ok = 0,
  InvalidTimestamp,
  EmptyBuffer,
  NoBracket,           // query outside available samples (no extrapolation)
  IntervalTooLarge,
  InvalidSample,
  MissingPosition,
  MissingAttitude,
  InvalidExtrinsics,
};

}  // namespace vmt

#endif  // VMT_NAV_TYPES_HPP
