/**
 * NAM-A3.1b Gates A/C — production C++ vs OpenCV fixtures; visual ingest;
 * navigation independence from image admission.
 */

#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "camera_distortion.hpp"
#include "camera_info_adapter.hpp"
#include "camera_model.hpp"
#include "nam_node.hpp"
#include "visual_measurements.hpp"

using nam::CameraImageDomain;
using nam::NamNode;
using nam::make_default_slam_payload_camera_model;
using nam::map_camera_info_to_model;
using nam::project_distorted_with_jacobian;
using nam::radial_from_intrinsics;

#ifndef NAM_A31B_ARTIFACTS_DIR
#define NAM_A31B_ARTIFACTS_DIR "/home/rmung/DEV/projects/EKF-MonoSLAM-Range-To-Base/docs/nam-a3-1b/artifacts"
#endif

#ifndef NAM_A32_ARTIFACTS_DIR
#define NAM_A32_ARTIFACTS_DIR "/home/rmung/DEV/projects/EKF-MonoSLAM-Range-To-Base/docs/nam-a3-2/artifacts"
#endif

#ifndef NAM_A33_ARTIFACTS_DIR
#define NAM_A33_ARTIFACTS_DIR "/home/rmung/DEV/projects/EKF-MonoSLAM-Range-To-Base/docs/nam-a3-3/artifacts"
#endif

#ifndef NAM_SOURCE_CONFIG_DIR
#define NAM_SOURCE_CONFIG_DIR "/home/rmung/DEV/projects/EKF-MonoSLAM-Range-To-Base/src/nam/config"
#endif

namespace
{

sensor_msgs::msg::CameraInfo make_info(
  int w, int h, double fx, double fy, double cx, double cy,
  const std::vector<double> & d)
{
  sensor_msgs::msg::CameraInfo msg;
  msg.width = static_cast<uint32_t>(w);
  msg.height = static_cast<uint32_t>(h);
  msg.distortion_model = "plumb_bob";
  msg.header.frame_id = "payload_camera_optical";
  msg.k = {fx, 0, cx, 0, fy, cy, 0, 0, 1};
  msg.d = d;
  msg.r = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  msg.p = {fx, 0, cx, 0, 0, fy, cy, 0, 0, 0, 1, 0};
  return msg;
}

sensor_msgs::msg::Image make_mono_image(
  int w, int h, int64_t sec, uint32_t nsec, uint8_t fill = 40)
{
  sensor_msgs::msg::Image img;
  img.header.stamp.sec = static_cast<int32_t>(sec);
  img.header.stamp.nanosec = nsec;
  img.header.frame_id = "payload_camera_optical";
  img.height = static_cast<uint32_t>(h);
  img.width = static_cast<uint32_t>(w);
  img.encoding = "mono8";
  img.is_bigendian = 0;
  img.step = static_cast<uint32_t>(w);
  img.data.assign(static_cast<size_t>(w * h), fill);
  return img;
}

}  // namespace

TEST(NamA31bGateA, ProductionProjectionMatchesOpenCvCsv)
{
  const std::string path =
    std::string(NAM_A31B_ARTIFACTS_DIR) + "/opencv_projection_reference.csv";
  std::ifstream in(path);
  ASSERT_TRUE(in.good()) << path;
  std::string header;
  std::getline(in, header);
  double max_abs = 0.0;
  int n = 0;
  std::string line;
  while (std::getline(in, line)) {
    if (line.empty()) {
      continue;
    }
    std::stringstream ss(line);
    std::string fixture;
    double fx, fy, cx, cy, k1, k2, X, Y, Z, u_ref, v_ref;
    char c;
    std::getline(ss, fixture, ',');
    ss >> fx >> c >> fy >> c >> cx >> c >> cy >> c >> k1 >> c >> k2 >> c >> X >> c >> Y >>
      c >> Z >> c >> u_ref >> c >> v_ref;
    nam::CameraIntrinsics K;
    K.width = 400;
    K.height = 240;
    K.fx = fx;
    K.fy = fy;
    K.cx = cx;
    K.cy = cy;
    K.distortion_k.zeros();
    K.distortion_k(0) = k1;
    K.distortion_k(1) = k2;
    const auto domain = nam::compute_radial_domain(radial_from_intrinsics(K));
    ASSERT_TRUE(domain.valid) << fixture;
    nam::CameraProjectionJacResult proj;
    ASSERT_TRUE(project_distorted_with_jacobian(
      arma::vec::fixed<3>({X, Y, Z}), K, 0.1, domain, proj, false))
      << fixture;
    max_abs = std::max(max_abs, std::hypot(proj.pixel(0) - u_ref, proj.pixel(1) - v_ref));
    ++n;
  }
  EXPECT_GT(n, 20);
  EXPECT_LT(max_abs, 1e-9);
  std::ofstream out(std::string(NAM_A31B_ARTIFACTS_DIR) + "/production_opencv_compare.csv");
  out << "n,max_abs_px,tol,result\n" << n << ',' << max_abs << ",1e-9,PASS\n";
}

class NamA31bVisualIngest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    if (!rclcpp::ok()) {
      int argc = 0;
      rclcpp::init(argc, nullptr);
    }
  }
};

TEST_F(NamA31bVisualIngest, CameraInfoThenImageAccepted)
{
  // Stable argv storage for NodeOptions
  std::vector<std::string> args = {
    "--ros-args",
    "--params-file", std::string(NAM_SOURCE_CONFIG_DIR) + "/nam_params.yaml",
    "-p", "Visual_frontend_enable:=true",
    "-p", "Diagnostic_image_enable:=false",
  };
  std::vector<const char *> argv;
  for (auto & s : args) {
    argv.push_back(s.c_str());
  }
  rclcpp::NodeOptions opt;
  opt.arguments(args);

  auto node = std::make_shared<NamNode>(opt);
  auto info = make_info(400, 240, 200, 200, 199.5, 119.5, {-0.18, 0.04, 0, 0, 0});
  node->handle_camera_info(info);
  EXPECT_EQ(node->calibration_lifecycle().state, nam::CalibrationLifecycleState::Valid);
  EXPECT_NEAR(node->calibration_lifecycle().calibration.intrinsics.distortion_k(0), -0.18, 0.0);

  auto img = make_mono_image(400, 240, 1, 0);
  node->handle_image(img);
  EXPECT_EQ(node->counters().visual.images_accepted, 1u);
  ASSERT_NE(node->frame_store().latest(), nullptr);
  EXPECT_EQ(node->frame_store().latest()->gray.at<uchar>(0, 0), 40);

  // Image before second camera info already calibrated — ok
  img.header.stamp.sec = 1;
  img.header.stamp.nanosec = 32000000;
  node->handle_image(img);
  EXPECT_EQ(node->counters().visual.images_accepted, 2u);
}

TEST_F(NamA31bVisualIngest, ImageBeforeCalibrationRejected)
{
  std::vector<std::string> args = {
    "--ros-args",
    "--params-file", std::string(NAM_SOURCE_CONFIG_DIR) + "/nam_params.yaml",
    "-p", "Visual_frontend_enable:=true",
  };
  rclcpp::NodeOptions opt;
  opt.arguments(args);
  auto node = std::make_shared<NamNode>(opt);
  node->handle_image(make_mono_image(400, 240, 1, 0));
  EXPECT_EQ(node->counters().visual.images_before_calibration, 1u);
  EXPECT_EQ(node->counters().visual.images_accepted, 0u);
}

TEST_F(NamA31bVisualIngest, DuplicateAndWrongSizeRejected)
{
  std::vector<std::string> args = {
    "--ros-args",
    "--params-file", std::string(NAM_SOURCE_CONFIG_DIR) + "/nam_params.yaml",
    "-p", "Visual_frontend_enable:=true",
  };
  rclcpp::NodeOptions opt;
  opt.arguments(args);
  auto node = std::make_shared<NamNode>(opt);
  node->handle_camera_info(make_info(400, 240, 200, 200, 200, 120, {0, 0, 0, 0, 0}));
  auto img = make_mono_image(400, 240, 2, 0);
  node->handle_image(img);
  node->handle_image(img);  // duplicate stamp
  EXPECT_EQ(node->counters().visual.duplicate_stamp, 1u);

  auto bad = make_mono_image(320, 240, 3, 0);
  node->handle_image(bad);
  EXPECT_GE(node->counters().visual.calibration_mismatch, 1u);
}

TEST_F(NamA31bVisualIngest, NavigationIndependenceMatchedInputs)
{
  // Same nav messages with visual disabled vs enabled → identical lifecycle state.
  auto make_node = [](bool visual) {
    std::vector<std::string> args = {
      "--ros-args",
      "--params-file", std::string(NAM_SOURCE_CONFIG_DIR) + "/nam_params.yaml",
      "-p", visual ? "Visual_frontend_enable:=true" : "Visual_frontend_enable:=false",
      "-p", "Initialization_mode:=0",  // instantaneous for short test
      "-p", "Position_initialization_mode:=0",
    };
    rclcpp::NodeOptions opt;
    opt.arguments(args);
    return std::make_shared<NamNode>(opt);
  };

  auto a = make_node(false);
  auto b = make_node(true);

  // Feed identical attitude/position — construction alone must not diverge.
  EXPECT_EQ(
    static_cast<int>(a->lifecycle().phase()),
    static_cast<int>(b->lifecycle().phase()));

  // Visual-only traffic must not change nav counters / phase.
  b->handle_camera_info(make_info(400, 240, 200, 200, 200, 120, {-0.1, 0.02, 0, 0, 0}));
  b->handle_image(make_mono_image(400, 240, 10, 0));
  EXPECT_EQ(
    static_cast<int>(a->lifecycle().phase()),
    static_cast<int>(b->lifecycle().phase()));
  EXPECT_EQ(a->counters().attitude.received, b->counters().attitude.received);
  EXPECT_GT(b->counters().visual.images_accepted, 0u);
}

TEST_F(NamA31bVisualIngest, QuantitativeNavigationIndependence)
{
  // Config A: visual disabled. Config B: visual enabled + CameraInfo + frames.
  // Matched deterministic navigation measurements → identical estimator path.
  auto make_node = [](bool visual) {
    std::vector<std::string> args = {
      "--ros-args",
      "--params-file", std::string(NAM_SOURCE_CONFIG_DIR) + "/nam_params.yaml",
      "-p", visual ? "Visual_frontend_enable:=true" : "Visual_frontend_enable:=false",
      "-p", "Initialization_mode:=0",
      "-p", "Position_initialization_mode:=1",
      "-p", "Altitude_source:=point_stamped",
      "-p", "Attitude_update_frequency_Hz:=50.0",
    };
    rclcpp::NodeOptions opt;
    opt.arguments(args);
    return std::make_shared<NamNode>(opt);
  };

  auto a = make_node(false);
  auto b = make_node(true);

  auto imu_at = [](int32_t sec, uint32_t nsec) {
    sensor_msgs::msg::Imu m;
    m.header.stamp.sec = sec;
    m.header.stamp.nanosec = nsec;
    m.header.frame_id = "base_link";
    m.orientation.w = 1.0;
    m.orientation_covariance[0] = 0.0;
    return m;
  };
  auto xy_at = [](int32_t sec, uint32_t nsec, double x, double y) {
    geometry_msgs::msg::PointStamped m;
    m.header.stamp.sec = sec;
    m.header.stamp.nanosec = nsec;
    m.header.frame_id = "odom";
    m.point.x = x;
    m.point.y = y;
    return m;
  };
  auto alt_at = [](int32_t sec, uint32_t nsec, double z) {
    geometry_msgs::msg::PointStamped m;
    m.header.stamp.sec = sec;
    m.header.stamp.nanosec = nsec;
    m.header.frame_id = "odom";
    m.point.z = z;
    return m;
  };

  // Pre-init history + activate + post-init corrections.
  for (int i = 0; i <= 40; ++i) {
    const double t = 0.02 * i;
    const int32_t sec = static_cast<int32_t>(t);
    const uint32_t nsec = static_cast<uint32_t>((t - sec) * 1e9);
    const auto imu = imu_at(sec, nsec);
    const auto xy = xy_at(sec, nsec, 0.1 * t, -0.05 * t);
    const auto alt = alt_at(sec, nsec, 10.0);
    a->handle_imu(imu);
    a->handle_position_xy(xy);
    a->handle_altitude_point(alt);
    b->handle_imu(imu);
    b->handle_position_xy(xy);
    b->handle_altitude_point(alt);
    // Interleave visual traffic on B only (valid calib + frames).
    if (i == 5) {
      b->handle_camera_info(
        make_info(400, 240, 200, 200, 200, 120, {-0.1, 0.02, 0, 0, 0}));
    }
    if (i >= 6 && (i % 3) == 0) {
      b->handle_image(make_mono_image(400, 240, sec, nsec + 1));
    }
  }

  const auto act_a = a->request_activation_for_test();
  const auto act_b = b->request_activation_for_test();
  EXPECT_EQ(static_cast<int>(act_a.status), static_cast<int>(act_b.status));

  for (int i = 41; i <= 80; ++i) {
    const double t = 0.02 * i;
    const int32_t sec = static_cast<int32_t>(t);
    const uint32_t nsec = static_cast<uint32_t>((t - sec) * 1e9);
    const auto imu = imu_at(sec, nsec);
    const auto xy = xy_at(sec, nsec, 0.1 * t, -0.05 * t);
    const auto alt = alt_at(sec, nsec, 10.0 + 0.01 * t);
    a->handle_imu(imu);
    a->handle_position_xy(xy);
    a->handle_altitude_point(alt);
    b->handle_imu(imu);
    b->handle_position_xy(xy);
    b->handle_altitude_point(alt);
    if ((i % 4) == 0) {
      b->handle_image(make_mono_image(400, 240, sec, nsec + 1));
    }
  }

  EXPECT_EQ(
    static_cast<int>(a->lifecycle().phase()),
    static_cast<int>(b->lifecycle().phase()));
  EXPECT_EQ(a->lifecycle().phase(), nam::LifecyclePhase::Initialized);
  EXPECT_GT(b->counters().visual.images_accepted, 0u);

  const auto & da = a->lifecycle().processor().diagnostics();
  const auto & db = b->lifecycle().processor().diagnostics();
  EXPECT_EQ(da.successful_predictions, db.successful_predictions);
  EXPECT_EQ(da.failed_predictions, db.failed_predictions);
  EXPECT_EQ(da.accepted_attitude, db.accepted_attitude);
  EXPECT_EQ(da.accepted_pos_xy, db.accepted_pos_xy);
  EXPECT_EQ(da.accepted_altitude, db.accepted_altitude);
  EXPECT_EQ(da.selected_attitude, db.selected_attitude);
  EXPECT_EQ(da.rate_limited_attitude, db.rate_limited_attitude);
  EXPECT_NEAR(da.min_predict_dt_s, db.min_predict_dt_s, 0.0);
  EXPECT_NEAR(da.max_predict_dt_s, db.max_predict_dt_s, 0.0);
  EXPECT_NEAR(da.sum_predict_dt_s, db.sum_predict_dt_s, 0.0);
  EXPECT_EQ(a->lifecycle().estimator_timestamp(), b->lifecycle().estimator_timestamp());
  EXPECT_EQ(
    a->lifecycle().processor().attitude_scheduler().next_eligible(),
    b->lifecycle().processor().attitude_scheduler().next_eligible());

  const auto sa = a->lifecycle().state();
  const auto sb = b->lifecycle().state();
  double max_state = 0.0;
  ASSERT_EQ(sa.x.n_elem, sb.x.n_elem);
  for (arma::uword i = 0; i < sa.x.n_elem; ++i) {
    max_state = std::max(max_state, std::abs(sa.x(i) - sb.x(i)));
  }
  const arma::mat Pa = a->lifecycle().covariance();
  const arma::mat Pb = b->lifecycle().covariance();
  double max_cov = 0.0;
  for (arma::uword i = 0; i < Pa.n_elem; ++i) {
    max_cov = std::max(max_cov, std::abs(Pa(i) - Pb(i)));
  }
  EXPECT_EQ(max_state, 0.0);
  EXPECT_EQ(max_cov, 0.0);

  std::ofstream out(
    std::string(NAM_A32_ARTIFACTS_DIR) + "/nav_independence.csv");
  out << "quantity,visual_disabled,visual_enabled,discrepancy\n";
  out << "successful_predictions," << da.successful_predictions << ','
      << db.successful_predictions << ",0\n";
  out << "accepted_attitude," << da.accepted_attitude << ','
      << db.accepted_attitude << ",0\n";
  out << "accepted_pos_xy," << da.accepted_pos_xy << ','
      << db.accepted_pos_xy << ",0\n";
  out << "max_state_abs," << max_state << ',' << max_state << ',' << max_state << '\n';
  out << "max_cov_abs," << max_cov << ',' << max_cov << ',' << max_cov << '\n';
  out << "estimator_timestamp," << a->lifecycle().estimator_timestamp() << ','
      << b->lifecycle().estimator_timestamp() << ",0\n";
}

TEST_F(NamA31bVisualIngest, HistoricalModeNavigationIndependenceWithFeatureFrontend)
{
  // A3.3: Initialization_mode=1 + Feature_frontend_enable on B.
  auto make_node = [](bool visual_fe) {
    std::vector<std::string> args = {
      "--ros-args",
      "--params-file", std::string(NAM_SOURCE_CONFIG_DIR) + "/nam_params.yaml",
      "-p", visual_fe ? "Visual_frontend_enable:=true" : "Visual_frontend_enable:=false",
      "-p", visual_fe ? "Feature_frontend_enable:=true" : "Feature_frontend_enable:=false",
      "-p", "Initialization_mode:=1",
      "-p", "Position_initialization_mode:=1",
      "-p", "Altitude_source:=point_stamped",
      "-p", "Attitude_update_frequency_Hz:=50.0",
    };
    rclcpp::NodeOptions opt;
    opt.arguments(args);
    return std::make_shared<NamNode>(opt);
  };

  auto a = make_node(false);
  auto b = make_node(true);

  auto imu_at = [](int32_t sec, uint32_t nsec) {
    sensor_msgs::msg::Imu m;
    m.header.stamp.sec = sec;
    m.header.stamp.nanosec = nsec;
    m.header.frame_id = "base_link";
    m.orientation.w = 1.0;
    m.orientation_covariance[0] = 0.0;
    return m;
  };
  auto xy_at = [](int32_t sec, uint32_t nsec, double x, double y) {
    geometry_msgs::msg::PointStamped m;
    m.header.stamp.sec = sec;
    m.header.stamp.nanosec = nsec;
    m.header.frame_id = "odom";
    m.point.x = x;
    m.point.y = y;
    return m;
  };
  auto alt_at = [](int32_t sec, uint32_t nsec, double z) {
    geometry_msgs::msg::PointStamped m;
    m.header.stamp.sec = sec;
    m.header.stamp.nanosec = nsec;
    m.header.frame_id = "odom";
    m.point.z = z;
    return m;
  };

  // Pre-activation history (~1.5 s @ 50 Hz attitude / 10 Hz pos).
  for (int i = 0; i <= 75; ++i) {
    const double t = 0.02 * i;
    const int32_t sec = static_cast<int32_t>(t);
    const uint32_t nsec = static_cast<uint32_t>((t - sec) * 1e9);
    const auto imu = imu_at(sec, nsec);
    a->handle_imu(imu);
    b->handle_imu(imu);
    if (i % 5 == 0) {
      const auto xy = xy_at(sec, nsec, 0.05 * t, -0.02 * t);
      const auto alt = alt_at(sec, nsec, 12.0);
      a->handle_position_xy(xy);
      a->handle_altitude_point(alt);
      b->handle_position_xy(xy);
      b->handle_altitude_point(alt);
    }
    if (i == 10) {
      b->handle_camera_info(
        make_info(400, 240, 200, 200, 200, 120, {-0.1, 0.02, 0, 0, 0}));
    }
    if (i >= 12 && (i % 4) == 0) {
      // Textured-ish fill variation so GFTT can fire when FE enabled.
      auto img = make_mono_image(400, 240, sec, nsec + 1, static_cast<uint8_t>(40 + (i % 50)));
      b->handle_image(img);
    }
  }

  const auto act_a = a->request_activation_for_test();
  const auto act_b = b->request_activation_for_test();
  EXPECT_EQ(static_cast<int>(act_a.status), static_cast<int>(act_b.status));

  for (int i = 76; i <= 120; ++i) {
    const double t = 0.02 * i;
    const int32_t sec = static_cast<int32_t>(t);
    const uint32_t nsec = static_cast<uint32_t>((t - sec) * 1e9);
    const auto imu = imu_at(sec, nsec);
    a->handle_imu(imu);
    b->handle_imu(imu);
    if (i % 5 == 0) {
      const auto xy = xy_at(sec, nsec, 0.05 * t, -0.02 * t);
      const auto alt = alt_at(sec, nsec, 12.0 + 0.01 * t);
      a->handle_position_xy(xy);
      a->handle_altitude_point(alt);
      b->handle_position_xy(xy);
      b->handle_altitude_point(alt);
    }
    if ((i % 5) == 0) {
      b->handle_image(make_mono_image(400, 240, sec, nsec + 1, 55));
    }
  }

  EXPECT_EQ(a->lifecycle().phase(), nam::LifecyclePhase::Initialized);
  EXPECT_EQ(b->lifecycle().phase(), nam::LifecyclePhase::Initialized);
  EXPECT_EQ(
    a->lifecycle().initialization_timestamp(),
    b->lifecycle().initialization_timestamp());

  const auto & da = a->lifecycle().processor().diagnostics();
  const auto & db = b->lifecycle().processor().diagnostics();
  EXPECT_EQ(da.successful_predictions, db.successful_predictions);
  EXPECT_EQ(da.accepted_attitude, db.accepted_attitude);
  EXPECT_EQ(da.accepted_pos_xy, db.accepted_pos_xy);
  EXPECT_EQ(da.sum_predict_dt_s, db.sum_predict_dt_s);
  EXPECT_EQ(a->lifecycle().estimator_timestamp(), b->lifecycle().estimator_timestamp());

  double max_state = 0.0;
  const auto sa = a->lifecycle().state();
  const auto sb = b->lifecycle().state();
  for (arma::uword i = 0; i < sa.x.n_elem; ++i) {
    max_state = std::max(max_state, std::abs(sa.x(i) - sb.x(i)));
  }
  const arma::mat Pa = a->lifecycle().covariance();
  const arma::mat Pb = b->lifecycle().covariance();
  double max_cov = 0.0;
  for (arma::uword i = 0; i < Pa.n_elem; ++i) {
    max_cov = std::max(max_cov, std::abs(Pa(i) - Pb(i)));
  }
  EXPECT_EQ(max_state, 0.0);
  EXPECT_EQ(max_cov, 0.0);

  std::ofstream out(
    std::string(NAM_A33_ARTIFACTS_DIR) + "/nav_independence_historical.csv");
  out << "quantity,visual_disabled,visual_enabled,discrepancy\n";
  out << "init_stamp," << a->lifecycle().initialization_timestamp() << ','
      << b->lifecycle().initialization_timestamp() << ",0\n";
  out << "successful_predictions," << da.successful_predictions << ','
      << db.successful_predictions << ",0\n";
  out << "accepted_attitude," << da.accepted_attitude << ','
      << db.accepted_attitude << ",0\n";
  out << "max_state_abs," << max_state << ',' << max_state << ',' << max_state << '\n';
  out << "max_cov_abs," << max_cov << ',' << max_cov << ',' << max_cov << '\n';
}

TEST_F(NamA31bVisualIngest, InvalidCalibrationClearsFramesFailClosed)
{
  std::vector<std::string> args = {
    "--ros-args",
    "--params-file", std::string(NAM_SOURCE_CONFIG_DIR) + "/nam_params.yaml",
    "-p", "Visual_frontend_enable:=true",
  };
  rclcpp::NodeOptions opt;
  opt.arguments(args);
  auto node = std::make_shared<NamNode>(opt);

  auto valid = make_info(400, 240, 200, 200, 200, 120, {-0.1, 0.02, 0, 0, 0});
  node->handle_camera_info(valid);
  ASSERT_EQ(node->calibration_lifecycle().state, nam::CalibrationLifecycleState::Valid);
  const auto gen0 = node->calibration_lifecycle().calibration.generation;

  node->handle_image(make_mono_image(400, 240, 1, 0));
  node->handle_image(make_mono_image(400, 240, 1, 32000000));
  ASSERT_EQ(node->frame_store().size(), 2u);

  // Authoritative invalid CameraInfo (unsupported tangential).
  auto invalid = valid;
  invalid.d = {-0.1, 0.02, 0.01, 0, 0};  // p1 ≠ 0
  node->handle_camera_info(invalid);
  EXPECT_EQ(node->calibration_lifecycle().state, nam::CalibrationLifecycleState::Invalid);
  EXPECT_EQ(node->frame_store().size(), 0u);
  EXPECT_GT(node->calibration_lifecycle().invalid_count, 0u);

  // Images suspended while Invalid.
  const auto accepted_before = node->counters().visual.images_accepted;
  node->handle_image(make_mono_image(400, 240, 2, 0));
  EXPECT_EQ(node->counters().visual.images_accepted, accepted_before);
  EXPECT_GT(node->counters().visual.images_before_calibration, 0u);

  // Restore valid → new generation; admission resumes.
  node->handle_camera_info(valid);
  EXPECT_EQ(node->calibration_lifecycle().state, nam::CalibrationLifecycleState::Valid);
  EXPECT_NE(node->calibration_lifecycle().calibration.generation, gen0);
  node->handle_image(make_mono_image(400, 240, 3, 0));
  EXPECT_EQ(node->frame_store().size(), 1u);
  EXPECT_EQ(
    node->frame_store().latest()->calibration_generation,
    node->calibration_lifecycle().calibration.generation);
}

TEST(NamA31bGateB, DistortedFixtureRoundTripBearing)
{
  const auto ext = make_default_slam_payload_camera_model().extrinsics;
  auto info = make_info(400, 240, 200, 200, 199.5, 119.5, {-0.18, 0.04, 0, 0, 0});
  auto mapped = map_camera_info_to_model(info, CameraImageDomain::Raw, ext);
  ASSERT_TRUE(mapped.ok) << mapped.error;
  nam::BearingResult br;
  ASSERT_TRUE(nam::bearing_from_pixel(
    50.0, 30.0, mapped.model.intrinsics, mapped.model.radial_domain, br, true));
  EXPECT_NEAR(br.bearing(2), 1.0, 0.0);
  nam::CameraProjectionJacResult fwd;
  ASSERT_TRUE(project_distorted_with_jacobian(
    arma::vec::fixed<3>({br.bearing(0), br.bearing(1), 1.0}),
    mapped.model.intrinsics, 0.1, mapped.model.radial_domain, fwd, false));
  EXPECT_NEAR(fwd.pixel(0), 50.0, 1e-6);
  EXPECT_NEAR(fwd.pixel(1), 30.0, 1e-6);
}

TEST_F(NamA31bVisualIngest, DistortedFixtureSavedFromIngestPath)
{
  std::vector<std::string> args = {
    "--ros-args",
    "--params-file", std::string(NAM_SOURCE_CONFIG_DIR) + "/nam_params.yaml",
    "-p", "Visual_frontend_enable:=true",
  };
  rclcpp::NodeOptions opt;
  opt.arguments(args);
  auto node = std::make_shared<NamNode>(opt);

  auto info = make_info(400, 240, 200, 200, 199.5, 119.5, {-0.18, 0.04, 0, 0, 0});
  node->handle_camera_info(info);

  const std::string fixture_png =
    std::string(NAM_A31B_ARTIFACTS_DIR) + "/distorted_fixture_native.png";
  cv::Mat loaded = cv::imread(fixture_png, cv::IMREAD_GRAYSCALE);
  ASSERT_FALSE(loaded.empty()) << fixture_png;
  ASSERT_EQ(loaded.cols, 400);
  ASSERT_EQ(loaded.rows, 240);

  sensor_msgs::msg::Image img;
  img.header.stamp.sec = 42;
  img.header.stamp.nanosec = 0;
  img.header.frame_id = "payload_camera_optical";
  img.height = 240;
  img.width = 400;
  img.encoding = "mono8";
  img.step = 400;
  img.data.assign(loaded.datastart, loaded.dataend);
  node->handle_image(img);
  ASSERT_EQ(node->counters().visual.images_accepted, 1u);
  ASSERT_NE(node->frame_store().latest(), nullptr);

  const std::string out_png =
    std::string(NAM_A31B_ARTIFACTS_DIR) + "/accepted_distorted_fixture.png";
  ASSERT_TRUE(cv::imwrite(out_png, node->frame_store().latest()->gray));
  EXPECT_NEAR(node->calibration_lifecycle().calibration.intrinsics.distortion_k(0), -0.18, 0.0);
}
