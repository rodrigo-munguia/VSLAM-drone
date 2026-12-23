#include "visual/camera_frame.hpp"

#include "timestamp.hpp"

namespace nam
{
namespace visual
{

FrameValidationStatus validate_camera_frame(
  const CameraFrame & frame,
  const CameraModelConfig * calibration)
{
  if (frame.gray.empty()) {
    return FrameValidationStatus::Empty;
  }
  if (frame.gray.type() != CV_8UC1) {
    return FrameValidationStatus::BadType;
  }
  if (frame.gray.cols <= 0 || frame.gray.rows <= 0) {
    return FrameValidationStatus::BadSize;
  }
  if (!timestamp_in_domain(frame.acquisition_stamp)) {
    return FrameValidationStatus::BadStamp;
  }
  if (calibration != nullptr) {
    if (!validate_camera_model(*calibration)) {
      return FrameValidationStatus::CalibrationMismatch;
    }
    if (frame.gray.cols != calibration->intrinsics.width ||
        frame.gray.rows != calibration->intrinsics.height) {
      return FrameValidationStatus::CalibrationMismatch;
    }
    if (calibration->generation != 0 &&
        frame.calibration_generation != calibration->generation) {
      return FrameValidationStatus::CalibrationMismatch;
    }
    if (!calibration->optical_frame.empty() && !frame.optical_frame.empty() &&
        frame.optical_frame != calibration->optical_frame) {
      return FrameValidationStatus::CalibrationMismatch;
    }
  }
  return FrameValidationStatus::Ok;
}

bool BoundedFrameStore::admit(
  const CameraFrame & frame, const CameraModelConfig & calibration)
{
  if (validate_camera_frame(frame, &calibration) != FrameValidationStatus::Ok) {
    return false;
  }
  CameraFrame owned = frame;
  // Ensure retained storage is independent of caller/ROS buffers.
  owned.gray = frame.gray.clone();
  if (count_ == 0) {
    slots_[0] = std::move(owned);
    latest_idx_ = 0;
    count_ = 1;
  } else if (count_ == 1) {
    const std::size_t next = 1 - latest_idx_;
    slots_[next] = std::move(owned);
    latest_idx_ = next;
    count_ = 2;
  } else {
    const std::size_t next = 1 - latest_idx_;
    slots_[next] = std::move(owned);
    latest_idx_ = next;
    ++overwrites_;
  }
  ++accepts_;
  return true;
}

void BoundedFrameStore::clear()
{
  slots_[0] = CameraFrame{};
  slots_[1] = CameraFrame{};
  count_ = 0;
  latest_idx_ = 0;
}

const CameraFrame * BoundedFrameStore::latest() const
{
  return count_ == 0 ? nullptr : &slots_[latest_idx_];
}

const CameraFrame * BoundedFrameStore::previous() const
{
  if (count_ < 2) {
    return nullptr;
  }
  return &slots_[1 - latest_idx_];
}

}  // namespace visual
}  // namespace nam
