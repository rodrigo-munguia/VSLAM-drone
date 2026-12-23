#ifndef VMT_ARUCO_DETECTOR_HPP
#define VMT_ARUCO_DETECTOR_HPP

// ROS-independent multi-marker ArUco detector (VMT-IMPL-A2).
//
// Supported input images (OpenCV Mats):
//   - CV_8UC1  — grayscale, used as-is
//   - CV_8UC3  — BGR color (OpenCV convention); converted to gray for detection
//
// Detection searches the full image. No undistortion, rectification, resize,
// camera intrinsics or marker size are required. Corner coordinates are in the
// original input image pixel frame.
//
// DetectStatus::Ok with an empty observation list means a valid image with no
// decoded markers. EmptyImage / UnsupportedFormat are input failures.

#include "aruco_detector_config.hpp"
#include "aruco_observation.hpp"

#include <opencv2/core.hpp>

#include <vector>

namespace vmt
{

enum class DetectStatus
{
  Ok = 0,
  EmptyImage,
  UnsupportedFormat,
};

class ArucoDetector
{
public:
  explicit ArucoDetector(const ArucoDetectorConfig & config = ArucoDetectorConfig());

  void set_config(const ArucoDetectorConfig & config);
  const ArucoDetectorConfig & config() const { return config_; }

  // Detect all successfully decoded markers. Does not modify `image`.
  // If rejected_corners is non-null, fills it with OpenCV rejected candidates
  // (optional diagnostic; does not affect observations).
  DetectStatus detect(
    const cv::Mat & image,
    MarkerObservationList & observations,
    std::vector<std::vector<cv::Point2f>> * rejected_corners = nullptr) const;

private:
  void rebuild_opencv_state();

  ArucoDetectorConfig config_;
  cv::Ptr<cv::aruco::Dictionary> dictionary_;
  cv::Ptr<cv::aruco::DetectorParameters> parameters_;
};

}  // namespace vmt

#endif  // VMT_ARUCO_DETECTOR_HPP
