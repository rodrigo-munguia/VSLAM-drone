#include "blas_runtime_report.hpp"

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>

TEST(BlasRuntimeReport, InspectDoesNotThrow)
{
  const auto info = localslam::inspect_blas_runtime();
  EXPECT_FALSE(info.effective.empty());
  EXPECT_FALSE(info.requested.empty());
}

TEST(BlasRuntimeReport, ReportIdempotent)
{
  rclcpp::init(0, nullptr);
  auto node = rclcpp::Node::make_shared("blas_runtime_test");
  localslam::report_blas_runtime(node->get_logger());
  localslam::report_blas_runtime(node->get_logger());  // second call no-op
  rclcpp::shutdown();
}
