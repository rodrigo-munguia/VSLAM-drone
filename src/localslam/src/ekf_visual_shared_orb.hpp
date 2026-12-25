#pragma once
// LSLAM-PERF-I4-CLOSE: production shared ORB1000 pool + F0 compatibility fallback.
// Env LSLAM_SHARED_ORB:
//   unset / orb1000 → shared ORB1000 (production default)
//   f0 / off / 0    → historical independent ORB paths
//   f1              → rejected (retired F1-T experiment)

#include <cstdint>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/features2d.hpp>

namespace localslam {

enum class SharedOrbMode {
  Off = 0,      // F0 independent ORB
  Orb1000 = 1,  // production shared ORB1000
};

/** Parse once; invalid / retired values throw std::invalid_argument. */
SharedOrbMode shared_orb_mode_from_env();

/** Human-readable mode label for diagnostics. */
const char * shared_orb_mode_label(SharedOrbMode mode);

struct FrameOrbPool {
  uint64_t image_seq{0};
  bool valid{false};
  bool shared_extract{false};
  int nfeatures_requested{0};
  std::vector<cv::KeyPoint> keypoints;
  cv::Mat descriptors;  // row i ↔ keypoints[i]; original ORB order
};

}  // namespace localslam
