#ifndef VMT_CAMERA_POSE_QUERY_HPP
#define VMT_CAMERA_POSE_QUERY_HPP

// Convenience: navigation buffers + extrinsics → camera pose at image time.

#include "camera_extrinsics.hpp"
#include "nav_buffer.hpp"

namespace vmt
{

class CameraPoseQuery
{
public:
  explicit CameraPoseQuery(
    const NavBufferConfig & nav_config = {},
    const CameraExtrinsics & extrinsics = {});

  NavigationStateProvider & navigation() { return nav_; }
  const NavigationStateProvider & navigation() const { return nav_; }

  void set_extrinsics(const CameraExtrinsics & extrinsics);
  const CameraExtrinsics & extrinsics() const { return extrinsics_; }

  // Query T_MC(t) at acquisition stamp. No latest-sample fallback.
  NavQueryStatus query(Timestamp stamp, CameraPose & out) const;

private:
  NavigationStateProvider nav_;
  CameraExtrinsics extrinsics_;
};

}  // namespace vmt

#endif  // VMT_CAMERA_POSE_QUERY_HPP
