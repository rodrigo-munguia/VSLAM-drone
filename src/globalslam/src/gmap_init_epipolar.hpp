#ifndef GLOBALSLAM_GMAP_INIT_EPIPOLAR_HPP_
#define GLOBALSLAM_GMAP_INIT_EPIPOLAR_HPP_

#include <vector>

#include <opencv2/calib3d.hpp>

namespace gmap_init_epipolar
{

inline cv::Mat inlier_mask(
  const std::vector<cv::Point2f> & previous, const std::vector<cv::Point2f> & current)
{
  // This OpenCV overload accepts seven pairs, including its seven-point fallback.
  if (previous.size() < 7 || previous.size() != current.size()) {
    return {};
  }

  cv::Mat mask;
  const auto fundamental = cv::findFundamentalMat(previous, current, cv::FM_RANSAC, 3, 0.99, mask);
  const int mask_length = mask.checkVector(1, CV_8U);
  if (fundamental.empty() || mask.dims != 2 || mask_length < 0 ||
    static_cast<std::size_t>(mask_length) != previous.size())
  {
    return {};
  }
  return mask;
}

}  // namespace gmap_init_epipolar

#endif
