#ifndef NAM_VISUAL_IMAGE_CONVERSION_HPP
#define NAM_VISUAL_IMAGE_CONVERSION_HPP

// Encoding → CV_8UC1 conversion (NAM-A3.1b). OpenCV only; no ROS types.

#include <opencv2/core.hpp>

#include <cstdint>
#include <string>

namespace nam
{
namespace visual
{

enum class ImageConversionStatus : std::uint8_t
{
  Ok = 0,
  UnsupportedEncoding = 1,
  InvalidInput = 2,
  ConversionFailure = 3,
};

struct ImageConversionResult
{
  ImageConversionStatus status = ImageConversionStatus::InvalidInput;
  cv::Mat gray;  // CV_8UC1 on success (may share or allocate)
  bool allocated = false;
};

// encoding: mono8, rgb8, bgr8, rgba8, bgra8 (case-sensitive ROS style).
// src must match channels for the encoding; depth CV_8U.
ImageConversionResult convert_to_grayscale_8u(
  const cv::Mat & src,
  const std::string & encoding);

bool encoding_supported(const std::string & encoding);

}  // namespace visual
}  // namespace nam

#endif  // NAM_VISUAL_IMAGE_CONVERSION_HPP
