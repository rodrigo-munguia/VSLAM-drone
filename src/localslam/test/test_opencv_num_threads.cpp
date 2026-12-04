#include <gtest/gtest.h>
#include <opencv2/core.hpp>
#include <rclcpp/rclcpp.hpp>

#include "opencv_thread_config.hpp"

TEST(OpenCvNumThreads, RejectsNegative)
{
  EXPECT_THROW(localslam::validate_opencv_num_threads(-1), std::runtime_error);
}

TEST(OpenCvNumThreads, ApplySetsEffectiveCount)
{
  rclcpp::init(0, nullptr);
  auto node = rclcpp::Node::make_shared("opencv_thread_test");
  localslam::configure_opencv_threads(1, node->get_logger());
  EXPECT_EQ(cv::getNumThreads(), 1);
  localslam::configure_opencv_threads(4, node->get_logger());
  EXPECT_EQ(cv::getNumThreads(), 4);
  rclcpp::shutdown();
}