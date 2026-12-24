// VMT-IMPL-A7a node integration: P (ROS→processor) + smoke-style J/O wiring.

#include "ros/vmt_node.hpp"

#include <cv_bridge/cv_bridge.hpp>
#include <gtest/gtest.h>
#include <opencv2/aruco.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/image_encodings.hpp>

#include <cmath>
#include <memory>
#include <string>
#include <vector>

namespace
{

using vmt::CameraExtrinsics;
using vmt::Quatd;
using vmt::Vec3d;
using vmt::VmtNode;
using vmt::quat_identity;

builtin_interfaces::msg::Time make_time(std::int64_t ns)
{
  builtin_interfaces::msg::Time t;
  t.sec = static_cast<std::int32_t>(ns / 1000000000LL);
  t.nanosec = static_cast<std::uint32_t>(ns % 1000000000LL);
  return t;
}

cv::Mat make_marker_bitmap(int id, int side_px, int margin_px)
{
  cv::Mat marker;
  cv::aruco::drawMarker(
    cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50), id, side_px,
    marker, 1);
  cv::Mat patch(
    side_px + 2 * margin_px, side_px + 2 * margin_px, CV_8UC1, cv::Scalar(255));
  marker.copyTo(patch(cv::Rect(margin_px, margin_px, side_px, side_px)));
  return patch;
}

void paste_marker(cv::Mat & gray, int id, int x, int y, int side_px = 140)
{
  const cv::Mat patch = make_marker_bitmap(id, side_px, 35);
  patch.copyTo(gray(cv::Rect(x, y, patch.cols, patch.rows)));
}

sensor_msgs::msg::Imu make_attitude(std::int64_t ns)
{
  sensor_msgs::msg::Imu m;
  m.header.stamp = make_time(ns);
  m.header.frame_id = "payload_ahrs";
  m.orientation.w = 1.0;
  m.orientation_covariance[0] = 0.0;
  m.angular_velocity_covariance[0] = -1.0;
  m.linear_acceleration_covariance[0] = -1.0;
  return m;
}

geometry_msgs::msg::PointStamped make_xyz(
  std::int64_t ns, double x, double y, double z)
{
  geometry_msgs::msg::PointStamped m;
  m.header.stamp = make_time(ns);
  m.header.frame_id = "odom";
  m.point.x = x;
  m.point.y = y;
  m.point.z = z;
  return m;
}

sensor_msgs::msg::CameraInfo make_info(std::int64_t ns, int w, int h, double f)
{
  sensor_msgs::msg::CameraInfo m;
  m.header.stamp = make_time(ns);
  m.header.frame_id = "payload_camera_optical";
  m.width = static_cast<std::uint32_t>(w);
  m.height = static_cast<std::uint32_t>(h);
  m.distortion_model = "plumb_bob";
  m.d = {0, 0, 0, 0, 0};
  const double cx = 0.5 * (w - 1);
  const double cy = 0.5 * (h - 1);
  m.k = {f, 0, cx, 0, f, cy, 0, 0, 1};
  m.r = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  m.p = {f, 0, cx, 0, 0, f, cy, 0, 0, 0, 1, 0};
  return m;
}

sensor_msgs::msg::Image mat_to_image(
  const cv::Mat & gray, std::int64_t ns)
{
  std_msgs::msg::Header h;
  h.stamp = make_time(ns);
  h.frame_id = "payload_camera_optical";
  cv_bridge::CvImage bridge(h, sensor_msgs::image_encodings::MONO8, gray);
  return *bridge.toImageMsg();
}

std::shared_ptr<VmtNode> make_test_node()
{
  rclcpp::NodeOptions options;
  options.parameter_overrides({
    rclcpp::Parameter("position_input_mode", std::string("complete_xyz")),
    rclcpp::Parameter("extrinsics_source", std::string("configured")),
    rclcpp::Parameter("extrinsics_p_bc_x", 0.0),
    rclcpp::Parameter("extrinsics_p_bc_y", 0.0),
    rclcpp::Parameter("extrinsics_p_bc_z", 0.0),
    rclcpp::Parameter("extrinsics_q_bc_w", 1.0),
    rclcpp::Parameter("extrinsics_q_bc_x", 0.0),
    rclcpp::Parameter("extrinsics_q_bc_y", 0.0),
    rclcpp::Parameter("extrinsics_q_bc_z", 0.0),
    rclcpp::Parameter("marker_side_length_m", 0.315),  // ~140px @ z=1.8, f=800
    rclcpp::Parameter("pending_image_max_wait_ns", static_cast<std::int64_t>(
      2'000'000'000LL)),
    rclcpp::Parameter("status_log_period_ms", 60000),
  });
  options.start_parameter_event_publisher(false);
  options.start_parameter_services(false);
  return std::make_shared<VmtNode>(options);
}

class VmtRosNodeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    int argc = 0;
    char ** argv = nullptr;
    if (!rclcpp::ok()) {
      rclcpp::init(argc, argv);
    }
  }
};

}  // namespace

TEST_F(VmtRosNodeTest, IndependentAttitudeAndPositionRates)
{
  auto node = make_test_node();
  ASSERT_TRUE(node->has_valid_extrinsics());

  // Dense attitude, sparse position (no raw IMU required).
  for (int i = 0; i < 10; ++i) {
    node->handle_attitude_for_test(make_attitude(i * 10'000'000LL));
  }
  node->handle_position_xyz_for_test(make_xyz(0, 0, 0, 0));
  node->handle_position_xyz_for_test(make_xyz(90'000'000LL, 0.1, 0, 0));

  EXPECT_GE(node->diagnostics().attitude_inserted, 10u);
  EXPECT_GE(node->diagnostics().position_inserted, 2u);
  EXPECT_EQ(node->diagnostics().attitude_rejected, 0u);
}

TEST_F(VmtRosNodeTest, SplitPositionCompositionOnNode)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides({
    rclcpp::Parameter("position_input_mode", std::string("split_xy_z")),
    rclcpp::Parameter("extrinsics_source", std::string("configured")),
    rclcpp::Parameter("extrinsics_q_bc_w", 1.0),
    rclcpp::Parameter("extrinsics_q_bc_x", 0.0),
    rclcpp::Parameter("extrinsics_q_bc_y", 0.0),
    rclcpp::Parameter("extrinsics_q_bc_z", 0.0),
    rclcpp::Parameter("status_log_period_ms", 60000),
  });
  options.start_parameter_event_publisher(false);
  options.start_parameter_services(false);
  auto node = std::make_shared<VmtNode>(options);

  geometry_msgs::msg::PointStamped xy;
  xy.header.stamp = make_time(500);
  xy.header.frame_id = "odom";
  xy.point.x = 2.0;
  xy.point.y = 3.0;
  geometry_msgs::msg::PointStamped alt = xy;
  alt.point.x = 0;
  alt.point.y = 0;
  alt.point.z = 11.0;

  node->handle_position_xy_for_test(xy);
  EXPECT_EQ(node->diagnostics().position_composed, 0u);
  node->handle_altitude_for_test(alt);
  EXPECT_EQ(node->diagnostics().position_composed, 1u);
  EXPECT_EQ(node->diagnostics().position_inserted, 1u);
}

TEST_F(VmtRosNodeTest, CompleteRosInputToProcessorSyntheticMarker)
{
  auto node = make_test_node();

  const int w = 640;
  const int h = 480;
  const double f = 800.0;
  const std::int64_t t0 = 1'000'000'000LL;
  const std::int64_t t1 = 1'100'000'000LL;
  const std::int64_t t_img = 1'050'000'000LL;

  node->handle_camera_info_for_test(make_info(t0, w, h, f));
  ASSERT_TRUE(node->has_valid_calibration());

  // Chronological within each stream; cross-topic OOO is OK within <1 s.
  node->handle_attitude_for_test(make_attitude(t0));
  node->handle_position_xyz_for_test(make_xyz(t0, 0, 0, 0));
  node->handle_attitude_for_test(make_attitude(t1));
  node->handle_position_xyz_for_test(make_xyz(t1, 0, 0, 0));

  cv::Mat gray(h, w, CV_8UC1, cv::Scalar(255));
  paste_marker(gray, 7, 220, 140, 140);
  node->handle_image_for_test(mat_to_image(gray, t_img));
  node->drain_for_test();

  EXPECT_GE(node->pending_diagnostics().processed, 1u);
  EXPECT_GE(node->diagnostics().decoded_markers, 1u);
  EXPECT_GE(node->processor().tracks().size(), 1u);
  EXPECT_TRUE(node->processor().has_processed_frame());
}

TEST_F(VmtRosNodeTest, ImageBeforeNavThenProcess)
{
  auto node = make_test_node();
  const int w = 640;
  const int h = 480;
  const std::int64_t t_img = 2'000'000'000LL;

  node->handle_camera_info_for_test(make_info(t_img - 100'000'000LL, w, h, 800.0));

  cv::Mat gray(h, w, CV_8UC1, cv::Scalar(255));
  paste_marker(gray, 3, 200, 120, 140);
  node->handle_image_for_test(mat_to_image(gray, t_img));
  EXPECT_EQ(node->pending_diagnostics().processed, 0u);
  EXPECT_GE(node->pending_diagnostics().enqueued, 1u);

  node->handle_attitude_for_test(make_attitude(t_img - 50'000'000LL));
  node->handle_position_xyz_for_test(make_xyz(t_img - 50'000'000LL, 0, 0, 0));
  node->handle_attitude_for_test(make_attitude(t_img + 50'000'000LL));
  node->handle_position_xyz_for_test(make_xyz(t_img + 50'000'000LL, 0, 0, 0));
  node->drain_for_test();

  EXPECT_GE(node->pending_diagnostics().processed, 1u);
}

TEST_F(VmtRosNodeTest, DelayedImageDoesNotResetViaSensorWatermark)
{
  // A8b1: AHRS advances far ahead of a late camera stamp — must NOT clear tracks.
  auto node = make_test_node();
  node->set_extrinsics_for_test(CameraExtrinsics{});
  node->handle_camera_info_for_test(make_info(0, 640, 480, 800.0));

  const std::int64_t t0 = 10'000'000'000LL;
  node->handle_attitude_for_test(make_attitude(t0));
  node->handle_position_xyz_for_test(make_xyz(t0, 0, 0, 1));
  // Fast AHRS 2 s ahead of the next image acquisition stamp.
  node->handle_attitude_for_test(make_attitude(t0 + 2'000'000'000LL));
  node->handle_position_xyz_for_test(make_xyz(t0 + 2'000'000'000LL, 0, 0, 1));

  cv::Mat gray(480, 640, CV_8UC1, cv::Scalar(255));
  paste_marker(gray, 7, 200, 120, 140);
  node->handle_image_for_test(mat_to_image(gray, t0 + 32'000'000LL));
  node->drain_for_test();

  EXPECT_EQ(node->diagnostics().clock_resets, 0u);
  EXPECT_GE(node->diagnostics().images_received, 1u);
}

TEST_F(VmtRosNodeTest, RosClockJumpClearsState)
{
  auto node = make_test_node();
  node->handle_attitude_for_test(make_attitude(5'000'000'000LL));
  node->handle_position_xyz_for_test(make_xyz(5'000'000'000LL, 1, 2, 3));
  EXPECT_GE(node->diagnostics().attitude_inserted, 1u);

  node->handle_clock_jump_for_test(-4'000'000'000LL);
  EXPECT_GE(node->diagnostics().clock_resets, 1u);
  EXPECT_EQ(node->processor().tracks().size(), 0u);
}

TEST_F(VmtRosNodeTest, StalePreResetMeasurementRejected)
{
  auto node = make_test_node();
  node->handle_attitude_for_test(make_attitude(100'000'000LL));
  node->handle_clock_jump_for_test(-50'000'000LL);
  EXPECT_GE(node->diagnostics().clock_resets, 1u);

  const auto before = node->diagnostics().attitude_inserted;
  // Far ahead of ROS time → previous-epoch leftover after rewind.
  const std::int64_t far_future =
    node->get_clock()->now().nanoseconds() + 10'000'000'000LL;
  node->handle_attitude_for_test(make_attitude(far_future));
  EXPECT_EQ(node->diagnostics().attitude_inserted, before);
  EXPECT_GE(node->diagnostics().stale_pre_reset_rejected, 1u);
}

TEST_F(VmtRosNodeTest, RejectsRawImuStyleUnavailableOrientation)
{
  auto node = make_test_node();
  auto imu = make_attitude(100);
  imu.orientation_covariance[0] = -1.0;  // like /payload/imu_raw
  node->handle_attitude_for_test(imu);
  EXPECT_EQ(node->diagnostics().attitude_inserted, 0u);
  EXPECT_GE(node->diagnostics().attitude_rejected, 1u);
}

TEST_F(VmtRosNodeTest, ConfirmationParameters)
{
  const auto load = [](std::vector<rclcpp::Parameter> overrides) {
      rclcpp::NodeOptions options;
      options.parameter_overrides(overrides);
      rclcpp::Node node("vmt_confirmation_params", options);
      return vmt::processor_config_from_params(
        vmt::declare_and_load_params(node)).track_manager.confirmation;
    };
  const auto def = load({});
  EXPECT_EQ(def.policy, vmt::ConfirmationPolicy::Evidence);
  EXPECT_EQ(def.min_accepted, 3);
  EXPECT_DOUBLE_EQ(def.min_duration_s, 0.5);
  EXPECT_DOUBLE_EQ(def.strong_fit_margin_px2, 0.25);
  EXPECT_EQ(load({{"confirmation_policy", "legacy_count"}}).policy,
    vmt::ConfirmationPolicy::LegacyCount);
  const auto c = load({
      {"confirmation_min_accepted", 5}, {"confirmation_min_duration_s", 1.0},
      {"confirmation_min_fit_margin_px2", 0.1},
      {"confirmation_strong_fit_margin_px2", 0.4},
      {"confirmation_min_viewpoint_deg", 15.0},
      {"confirmation_fit_clip_px2", 2.0}});
  EXPECT_EQ(c.min_accepted, 5);
  EXPECT_DOUBLE_EQ(c.min_duration_s, 1.0);
  EXPECT_DOUBLE_EQ(c.min_fit_margin_px2, 0.1);
  EXPECT_DOUBLE_EQ(c.strong_fit_margin_px2, 0.4);
  EXPECT_DOUBLE_EQ(c.min_viewpoint_deg, 15.0);
  EXPECT_DOUBLE_EQ(c.fit_clip_px2, 2.0);
  EXPECT_THROW(load({{"confirmation_policy", "other"}}), std::invalid_argument);
  EXPECT_THROW(load({{"confirmation_min_accepted", 0}}), std::invalid_argument);
  EXPECT_THROW(
    load({{"confirmation_strong_fit_margin_px2", 5.0}}), std::invalid_argument);
}

TEST_F(VmtRosNodeTest, CornerRefinementParameters)
{
  const auto load = [](std::vector<rclcpp::Parameter> overrides) {
      rclcpp::NodeOptions options;
      options.parameter_overrides(overrides);
      rclcpp::Node node("vmt_refine_params", options);
      return vmt::processor_config_from_params(
        vmt::declare_and_load_params(node)).detector;
    };
  const auto def = load({});
  EXPECT_EQ(def.corner_refine, vmt::ArucoCornerRefine::AdaptiveSubpix);
  EXPECT_DOUBLE_EQ(def.adaptive_window_beta, 0.40);
  EXPECT_EQ(def.adaptive_window_min, 2);
  EXPECT_EQ(def.adaptive_window_max, 5);
  const auto fixed = load({{"aruco_corner_refine", "subpix"}});
  EXPECT_EQ(fixed.corner_refine, vmt::ArucoCornerRefine::Subpix);
  EXPECT_EQ(fixed.corner_refinement_win_size, 5);
  EXPECT_EQ(load({{"aruco_corner_refine", "none"}}).corner_refine,
    vmt::ArucoCornerRefine::None);
  const auto c = load({
      {"aruco_corner_refine", "adaptive_subpix"},
      {"aruco_adaptive_window_beta", 0.3},
      {"aruco_adaptive_window_min", 1},
      {"aruco_adaptive_window_max", 7}});
  EXPECT_EQ(c.corner_refine, vmt::ArucoCornerRefine::AdaptiveSubpix);
  EXPECT_DOUBLE_EQ(c.adaptive_window_beta, 0.3);
  EXPECT_EQ(c.adaptive_window_min, 1);
  EXPECT_EQ(c.adaptive_window_max, 7);
  EXPECT_THROW(load({{"aruco_corner_refine", "bogus"}}), std::invalid_argument);
  EXPECT_THROW(load({{"aruco_adaptive_window_min", 0}}), std::invalid_argument);
}
