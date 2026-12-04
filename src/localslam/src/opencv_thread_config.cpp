#include "opencv_thread_config.hpp"

#include <stdexcept>

namespace localslam {

void validate_opencv_num_threads(int requested)
{
  if (requested < 0) {
    throw std::runtime_error(
      "OpenCV_num_threads must be >= 0 (0 = OpenCV default pool size).");
  }
  const int cpus = cv::getNumberOfCPUs();
  if (cpus > 0 && requested > cpus) {
    throw std::runtime_error(
      "OpenCV_num_threads=" + std::to_string(requested) +
      " exceeds cv::getNumberOfCPUs()=" + std::to_string(cpus) + ".");
  }
}

void configure_opencv_threads(int requested, const rclcpp::Logger & logger)
{
  validate_opencv_num_threads(requested);
  cv::setNumThreads(requested);
  const int effective = cv::getNumThreads();
  RCLCPP_INFO(
    logger,
    "OpenCV_num_threads requested=%d effective=%d (process-wide pool; "
    "COMPUTE-B1 default minimizes oversubscription with single-thread Armadillo/BLAS)",
    requested, effective);
}

}  // namespace localslam