#include "visual/image_conversion.hpp"

#include <opencv2/imgproc.hpp>

namespace nam
{
namespace visual
{

bool encoding_supported(const std::string & encoding)
{
  return encoding == "mono8" || encoding == "rgb8" || encoding == "bgr8" ||
         encoding == "rgba8" || encoding == "bgra8";
}

ImageConversionResult convert_to_grayscale_8u(
  const cv::Mat & src,
  const std::string & encoding)
{
  ImageConversionResult out;
  if (src.empty() || src.depth() != CV_8U) {
    out.status = ImageConversionStatus::InvalidInput;
    return out;
  }
  if (!encoding_supported(encoding)) {
    out.status = ImageConversionStatus::UnsupportedEncoding;
    return out;
  }
  try {
    if (encoding == "mono8") {
      if (src.channels() != 1) {
        out.status = ImageConversionStatus::InvalidInput;
        return out;
      }
      out.gray = src;  // shared storage
      out.allocated = false;
      out.status = ImageConversionStatus::Ok;
      return out;
    }
    int code = -1;
    int expect_ch = 0;
    if (encoding == "bgr8") {
      code = cv::COLOR_BGR2GRAY;
      expect_ch = 3;
    } else if (encoding == "rgb8") {
      code = cv::COLOR_RGB2GRAY;
      expect_ch = 3;
    } else if (encoding == "bgra8") {
      code = cv::COLOR_BGRA2GRAY;
      expect_ch = 4;
    } else if (encoding == "rgba8") {
      code = cv::COLOR_RGBA2GRAY;
      expect_ch = 4;
    }
    if (src.channels() != expect_ch) {
      out.status = ImageConversionStatus::InvalidInput;
      return out;
    }
    cv::cvtColor(src, out.gray, code);
    out.allocated = true;
    out.status = ImageConversionStatus::Ok;
    return out;
  } catch (const cv::Exception &) {
    out.status = ImageConversionStatus::ConversionFailure;
    out.gray.release();
    return out;
  }
}

}  // namespace visual
}  // namespace nam
