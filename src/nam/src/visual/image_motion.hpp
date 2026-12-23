#ifndef NAM_VISUAL_IMAGE_MOTION_HPP
#define NAM_VISUAL_IMAGE_MOTION_HPP

// Mean image motion and soft detection-cell priorities (NAM-A5).
// Priorities only order otherwise eligible cells: exclusion masks stay hard.

#include <opencv2/core.hpp>

#include <vector>

namespace nam
{
namespace visual
{

struct ImageMotionEstimate
{
  bool valid{false};
  double mean_du{0.0};  // px per second
  double mean_dv{0.0};
  double sample_count{0.0};
};

// Mean displacement rate over successfully tracked points (status != 0).
// Invalid when sizes differ, dt is not positive or samples are too few.
ImageMotionEstimate estimate_image_motion_from_tracks(
  const std::vector<cv::Point2f> & prev,
  const std::vector<cv::Point2f> & curr,
  const std::vector<uchar> & status,
  double dt_s);

// True when the motion is valid and fast enough to define a direction.
bool image_motion_has_direction(const ImageMotionEstimate & motion);

// Row-major rows×cols priorities in [0, 1]: 1 on the newly exposed side
// (opposite to the flow), 0 on the outgoing side, 0.5 everywhere when the
// motion has no direction. Empty on invalid dimensions.
void compute_motion_cell_priorities(
  int rows, int cols, int img_w, int img_h,
  const ImageMotionEstimate & motion,
  std::vector<float> & out_priorities);

}  // namespace visual
}  // namespace nam

#endif  // NAM_VISUAL_IMAGE_MOTION_HPP
