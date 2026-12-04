#ifndef LOCALSLAM_OPENCV_THREAD_CONFIG_HPP
#define LOCALSLAM_OPENCV_THREAD_CONFIG_HPP

#include <opencv2/core.hpp>
#include <rclcpp/rclcpp.hpp>

namespace localslam {

/** Reject invalid OpenCV_num_threads (negative or above hardware cap). */
void validate_opencv_num_threads(int requested);

/**
 * Apply cv::setNumThreads once at LocalSLAM init (before visual ORB/FLANN).
 * OpenCV thread pool is process-wide: affects all OpenCV users in this OS process
 * (e.g. composable Plot2 / control if loaded in the same component_container).
 */
void configure_opencv_threads(int requested, const rclcpp::Logger & logger);

}  // namespace localslam

#endif