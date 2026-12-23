#ifndef NAM_VISUAL_CAMERA_FRAME_HPP
#define NAM_VISUAL_CAMERA_FRAME_HPP

// ROS-independent timestamped grayscale camera frame (NAM-A3.1b).
// OpenCV Mat ownership is reference-counted; retained frames must own pixels
// (clone on admit) so ROS callback storage can be released safely.

#include "camera_model.hpp"
#include "timestamp.hpp"

#include <opencv2/core.hpp>

#include <cstdint>
#include <string>

namespace nam
{
namespace visual
{

struct CameraFrame
{
  Timestamp acquisition_stamp = 0;
  std::uint64_t sequence = 0;
  std::uint64_t calibration_generation = 0;
  std::string optical_frame;
  // Canonical grayscale: CV_8UC1, continuous preferred but not required.
  cv::Mat gray;
};

enum class FrameValidationStatus : std::uint8_t
{
  Ok = 0,
  Empty = 1,
  BadType = 2,
  BadSize = 3,
  BadStamp = 4,
  CalibrationMismatch = 5,
};

FrameValidationStatus validate_camera_frame(
  const CameraFrame & frame,
  const CameraModelConfig * calibration = nullptr);

// Latest + previous accepted frames. Capacity is exactly 2.
class BoundedFrameStore
{
public:
  static constexpr std::size_t kCapacity = 2;

  bool empty() const { return count_ == 0; }
  std::size_t size() const { return count_; }
  std::uint64_t overwrite_count() const { return overwrites_; }
  std::uint64_t accept_count() const { return accepts_; }

  // Stores a deep-owned copy of frame.gray. Returns false if validation fails;
  // previous store contents are preserved.
  bool admit(const CameraFrame & frame, const CameraModelConfig & calibration);

  // Clears both slots (e.g. material calibration change).
  void clear();

  const CameraFrame * latest() const;
  const CameraFrame * previous() const;

private:
  CameraFrame slots_[kCapacity];
  std::size_t count_ = 0;
  std::size_t latest_idx_ = 0;
  std::uint64_t overwrites_ = 0;
  std::uint64_t accepts_ = 0;
};

}  // namespace visual
}  // namespace nam

#endif  // NAM_VISUAL_CAMERA_FRAME_HPP
