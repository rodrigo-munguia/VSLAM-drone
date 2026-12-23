#ifndef NAM_CAMERA_INFO_ADAPTER_HPP
#define NAM_CAMERA_INFO_ADAPTER_HPP

// ROS CameraInfo → CameraModelConfig (NAM-A3.1b). Part of nam_ros.
// Reuses LocalSLAM A8 contract ideas; rejects skew, p1/p2/k3, ROI, binning.
// Operational path requires full-image radial-domain coverage.

#include "camera_model.hpp"

#include <sensor_msgs/msg/camera_info.hpp>

#include <cstdint>
#include <string>

namespace nam
{

enum class CalibrationLifecycleState : std::uint8_t
{
  Awaiting = 0,
  Valid = 1,
  Invalid = 2,
};

struct CameraInfoMapResult
{
  bool ok = false;
  std::string error;
  CameraModelConfig model;
  // True when content matches previous valid calibration (ignore stamp).
  bool identical_to_previous = false;
};

struct CalibrationLifecycle
{
  CalibrationLifecycleState state = CalibrationLifecycleState::Awaiting;
  CameraModelConfig calibration;
  std::uint64_t next_generation = 1;
  std::uint64_t invalid_count = 0;
  std::uint64_t accepted_count = 0;
  std::uint64_t identical_repeat_count = 0;
};

// image_domain: "raw" or "rectified". Extrinsics come from payload_default.
CameraInfoMapResult map_camera_info_to_model(
  const sensor_msgs::msg::CameraInfo & msg,
  CameraImageDomain domain,
  const CameraExtrinsics & payload_extrinsics,
  double min_depth_m = 0.1,
  double unsupported_eps = 1e-9);

// Apply mapped calibration to lifecycle. Material change → new generation + ok.
// Identical repeat → identical_to_previous, generation unchanged.
// Invalid / unsupported → state Invalid (fail-closed). Image admission must
// remain suspended until a later Valid restore. Caller must clear retained
// frames so previous/current pairs cannot span an invalid interval. The
// previous calibration object may still be readable for diagnostics but is
// not authoritative while state != Valid. Restoration always assigns a new
// generation (identical-repeat path requires state == Valid).
bool apply_camera_info_to_lifecycle(
  CalibrationLifecycle & life,
  const sensor_msgs::msg::CameraInfo & msg,
  CameraImageDomain domain,
  const CameraExtrinsics & payload_extrinsics,
  double min_depth_m = 0.1);

bool camera_models_intrinsics_equal(
  const CameraModelConfig & a,
  const CameraModelConfig & b,
  double eps = 1e-9);

}  // namespace nam

#endif  // NAM_CAMERA_INFO_ADAPTER_HPP
