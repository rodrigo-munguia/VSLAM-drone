// LD_PRELOAD shim for A2 R1 only: force OpenCV thread pool to 1 at library init.
#include <opencv2/core.hpp>

__attribute__((constructor)) static void lslam_compute_a2_force_opencv_threads()
{
  cv::setNumThreads(1);
}