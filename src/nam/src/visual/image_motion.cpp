#include "visual/image_motion.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace nam
{
namespace visual
{
namespace
{

constexpr int kMinMotionSamples = 3;
// Below this image speed (hover) the flow direction is noise.
constexpr double kMinDirectionalSpeedPxS = 5.0;

}  // namespace

ImageMotionEstimate estimate_image_motion_from_tracks(
  const std::vector<cv::Point2f> & prev,
  const std::vector<cv::Point2f> & curr,
  const std::vector<uchar> & status,
  double dt_s)
{
  ImageMotionEstimate out;
  if (prev.size() != curr.size() || prev.size() != status.size() ||
      !std::isfinite(dt_s) || dt_s <= 0.0)
  {
    return out;
  }
  double sum_du = 0.0;
  double sum_dv = 0.0;
  int n = 0;
  for (std::size_t i = 0; i < prev.size(); ++i) {
    const double du = static_cast<double>(curr[i].x) - prev[i].x;
    const double dv = static_cast<double>(curr[i].y) - prev[i].y;
    if (status[i] == 0 || !std::isfinite(du) || !std::isfinite(dv)) {
      continue;
    }
    sum_du += du;
    sum_dv += dv;
    ++n;
  }
  out.sample_count = static_cast<double>(n);
  if (n < kMinMotionSamples) {
    return out;
  }
  out.mean_du = sum_du / (n * dt_s);
  out.mean_dv = sum_dv / (n * dt_s);
  out.valid = std::isfinite(out.mean_du) && std::isfinite(out.mean_dv);
  return out;
}

bool image_motion_has_direction(const ImageMotionEstimate & motion)
{
  return motion.valid &&
         std::hypot(motion.mean_du, motion.mean_dv) >= kMinDirectionalSpeedPxS;
}

void compute_motion_cell_priorities(
  int rows, int cols, int img_w, int img_h,
  const ImageMotionEstimate & motion,
  std::vector<float> & out_priorities)
{
  out_priorities.clear();
  if (rows <= 0 || cols <= 0 || img_w <= 0 || img_h <= 0) {
    return;
  }
  out_priorities.assign(
    static_cast<std::size_t>(rows) * static_cast<std::size_t>(cols), 0.5f);
  if (!image_motion_has_direction(motion)) {
    return;
  }
  const double speed = std::hypot(motion.mean_du, motion.mean_dv);
  const double dir_u = motion.mean_du / speed;
  const double dir_v = motion.mean_dv / speed;
  // Largest projection of an image corner on the flow direction.
  const double extent =
    0.5 * (std::abs(dir_u) * img_w + std::abs(dir_v) * img_h);
  for (int r = 0; r < rows; ++r) {
    for (int c = 0; c < cols; ++c) {
      const double du = ((c + 0.5) / cols - 0.5) * img_w;
      const double dv = ((r + 0.5) / rows - 0.5) * img_h;
      const double along = (du * dir_u + dv * dir_v) / extent;
      out_priorities[static_cast<std::size_t>(r * cols + c)] =
        static_cast<float>(std::clamp(0.5 * (1.0 - along), 0.0, 1.0));
    }
  }
}

}  // namespace visual
}  // namespace nam
