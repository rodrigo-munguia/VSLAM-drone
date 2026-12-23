/**
 * NAM-A2a.6c: ROS parameter declaration / loading / validation / immutability.
 */

#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>
#include <regex>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>

#include "nam_config.hpp"
#include "nam_ros_parameters.hpp"

using nam::NamConfig;
using nam::NamRosAdapterConfig;

namespace
{

rclcpp::NodeOptions with_overrides(std::vector<rclcpp::Parameter> overrides)
{
  rclcpp::NodeOptions o;
  o.parameter_overrides(std::move(overrides));
  return o;
}

std::set<std::string> yaml_keys()
{
  std::ifstream f(std::string(NAM_SOURCE_CONFIG_DIR) + "/nam_params.yaml");
  std::stringstream ss;
  ss << f.rdbuf();
  const std::string text = ss.str();
  std::set<std::string> keys;
  const std::regex re(R"(^ {4}([A-Za-z][A-Za-z0-9_]*):)", std::regex::multiline);
  for (auto it = std::sregex_iterator(text.begin(), text.end(), re);
    it != std::sregex_iterator(); ++it)
  {
    keys.insert((*it)[1].str());
  }
  return keys;
}

}  // namespace

TEST(NamRosParameters, DefaultsMatchShippedDefaults)
{
  rclcpp::Node node("nam_param_defaults");
  NamConfig cfg;
  std::string err;
  ASSERT_TRUE(nam::load_nam_config_from_node(node, cfg, err)) << err;

  const NamConfig d = NamConfig::ShippedDefaults();
  EXPECT_EQ(cfg.motion.lambda_omega, d.motion.lambda_omega);
  EXPECT_EQ(cfg.process_noise.sigma_accel, d.process_noise.sigma_accel);
  EXPECT_EQ(cfg.measurements.Sigma_pos_z, d.measurements.Sigma_pos_z);
  EXPECT_EQ(cfg.measurements.Velocity_aiding_enable, false);
  EXPECT_EQ(cfg.attitude_scheduling.attitude_update_frequency_hz, 50.0);
  EXPECT_EQ(cfg.measurement_buffering.Measurement_buffer_max_size, 256);
  EXPECT_EQ(cfg.historical_attitude.Initialization_attitude_history_min_samples, 10);
  EXPECT_EQ(cfg.historical_position.Initialization_position_max_age_s, 0.3);
  EXPECT_EQ(cfg.lifecycle.Initialization_mode, 1);
  EXPECT_EQ(cfg.lifecycle.Position_initialization_mode, 1);
  EXPECT_EQ(cfg.gating.altitude.nis_threshold, 3.841);
  EXPECT_FALSE(cfg.gating.attitude.enabled);
  EXPECT_EQ(nam::validate_nam_config(cfg), nam::NamConfigStatus::Ok);
}

TEST(NamRosParameters, EveryYamlKeyIsDeclaredAndImmutable)
{
  rclcpp::Node node("nam_param_yaml_keys");
  NamConfig cfg;
  std::string err;
  ASSERT_TRUE(nam::load_nam_config_from_node(node, cfg, err)) << err;

  const auto keys = yaml_keys();
  ASSERT_GE(keys.size(), 60u);
  const auto frozen_vec = nam::nam_immutable_parameter_names();
  const std::set<std::string> frozen(frozen_vec.begin(), frozen_vec.end());
  EXPECT_EQ(frozen.size(), frozen_vec.size()) << "duplicate immutable names";

  for (const auto & k : keys) {
    EXPECT_TRUE(node.has_parameter(k)) << "YAML key not declared: " << k;
    EXPECT_EQ(frozen.count(k), 1u) << "YAML key not in immutable list: " << k;
  }
  for (const auto & k : frozen) {
    EXPECT_EQ(keys.count(k), 1u) << "immutable name missing from YAML: " << k;
    EXPECT_TRUE(node.has_parameter(k)) << "immutable name not declared: " << k;
  }
  std::cout << "NAM_A2A6C_PARAM_YAML_KEYS=" << keys.size()
            << " DECLARED_IMMUTABLE=" << frozen.size() << std::endl;
}

TEST(NamRosParameters, ShippedYamlLoadsAndMatchesShippedDefaults)
{
  rclcpp::NodeOptions o;
  o.arguments(
  {"--ros-args", "--params-file",
    std::string(NAM_SOURCE_CONFIG_DIR) + "/nam_params.yaml"});
  rclcpp::Node node("nam_param_yaml_file", o);
  NamConfig cfg;
  std::string err;
  ASSERT_TRUE(nam::load_nam_config_from_node(node, cfg, err)) << err;
  const NamConfig d = NamConfig::ShippedDefaults();
  EXPECT_EQ(cfg.motion.lambda_omega, d.motion.lambda_omega);
  EXPECT_EQ(cfg.measurements.Sigma_att_x, d.measurements.Sigma_att_x);
  EXPECT_EQ(cfg.measurements.Sigma_pos_z, d.measurements.Sigma_pos_z);
  EXPECT_EQ(cfg.measurements.Sigma_alt, d.measurements.Sigma_alt);
  EXPECT_EQ(cfg.initialization.Sigma_init_v_unobserved, d.initialization.Sigma_init_v_unobserved);
  EXPECT_EQ(cfg.gating.position_xy.nis_threshold, d.gating.position_xy.nis_threshold);
  EXPECT_EQ(cfg.gating.velocity_world.nis_threshold, d.gating.velocity_world.nis_threshold);
  EXPECT_EQ(cfg.attitude_scheduling.attitude_update_frequency_hz,
    d.attitude_scheduling.attitude_update_frequency_hz);
  EXPECT_EQ(cfg.measurement_buffering.Measurement_reorder_window_ms,
    d.measurement_buffering.Measurement_reorder_window_ms);
  EXPECT_EQ(cfg.historical_attitude.Initialization_attitude_max_relative_rotation_rad,
    d.historical_attitude.Initialization_attitude_max_relative_rotation_rad);
  EXPECT_EQ(cfg.historical_position.Initialization_position_history_max_samples,
    d.historical_position.Initialization_position_history_max_samples);
  EXPECT_EQ(cfg.historical_uncertainty.Sigma_init_v_historical,
    d.historical_uncertainty.Sigma_init_v_historical);
  EXPECT_EQ(cfg.lifecycle.Initialization_sync_tolerance_ms,
    d.lifecycle.Initialization_sync_tolerance_ms);
  NamRosAdapterConfig a;
  ASSERT_TRUE(nam::load_nam_ros_adapter_config_from_node(node, a, err)) << err;
  EXPECT_EQ(a.world_frame_id, "odom");
  EXPECT_EQ(a.altitude_source, NamRosAdapterConfig::ShippedDefaults().altitude_source);
}

TEST(NamRosParameters, OverridesApplied)
{
  rclcpp::Node node(
    "nam_param_overrides",
    with_overrides(
  {
    rclcpp::Parameter("Lambda_v", 0.3),
    rclcpp::Parameter("Sigma_att_x", 0.1),
    rclcpp::Parameter("Sigma_alpha", 0.02),
    rclcpp::Parameter("Velocity_aiding_enable", true),
    rclcpp::Parameter("Gate_pos_xy_enable", true),
    rclcpp::Parameter("Gate_pos_xy_nis_threshold", 9.21),
    rclcpp::Parameter("Measurement_buffer_max_size", 128),
    rclcpp::Parameter("Measurement_reorder_window_ms", 12.5),
    rclcpp::Parameter("Position_initialization_mode", 0),
    rclcpp::Parameter("Initialization_mode", 0),
    rclcpp::Parameter("Attitude_update_frequency_Hz", 25.0),
  }));
  NamConfig cfg;
  std::string err;
  ASSERT_TRUE(nam::load_nam_config_from_node(node, cfg, err)) << err;
  EXPECT_EQ(cfg.motion.lambda_v, 0.3);
  EXPECT_EQ(cfg.measurements.Sigma_att_x, 0.1);
  EXPECT_EQ(cfg.process_noise.sigma_alpha, 0.02);
  EXPECT_TRUE(cfg.measurements.Velocity_aiding_enable);
  EXPECT_TRUE(cfg.gating.position_xy.enabled);
  EXPECT_EQ(cfg.gating.position_xy.nis_threshold, 9.21);
  EXPECT_EQ(cfg.measurement_buffering.Measurement_buffer_max_size, 128);
  EXPECT_EQ(cfg.measurement_buffering.Measurement_reorder_window_ms, 12.5);
  EXPECT_EQ(cfg.lifecycle.Position_initialization_mode, 0);
  EXPECT_EQ(cfg.lifecycle.Initialization_mode, 0);
  EXPECT_EQ(cfg.attitude_scheduling.attitude_update_frequency_hz, 25.0);
  // Untouched keys keep shipped defaults.
  EXPECT_EQ(cfg.measurements.Sigma_att_y, 0.05);
}

TEST(NamRosParameters, InvalidValuesRejectedNotClamped)
{
  struct Case
  {
    const char * label;
    rclcpp::Parameter p;
  };
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const std::vector<Case> cases = {
    {"negative sigma", rclcpp::Parameter("Sigma_pos_x", -1.0)},
    {"zero sigma", rclcpp::Parameter("Sigma_alt", 0.0)},
    {"NaN sigma", rclcpp::Parameter("Sigma_vel_y", nan)},
    {"negative lambda", rclcpp::Parameter("Lambda_omega", -0.1)},
    {"bad init mode", rclcpp::Parameter("Initialization_mode", 7)},
    {"bad position mode", rclcpp::Parameter("Position_initialization_mode", 2)},
    {"negative reorder window", rclcpp::Parameter("Measurement_reorder_window_ms", -5.0)},
    {"zero buffer size", rclcpp::Parameter("Measurement_buffer_max_size", 0)},
    {"NaN frequency", rclcpp::Parameter("Attitude_update_frequency_Hz", nan)},
    {"negative frequency", rclcpp::Parameter("Velocity_update_frequency_Hz", -1.0)},
    {"min_samples < 2",
      rclcpp::Parameter("Initialization_attitude_history_min_samples", 1)},
    {"int overflow",
      rclcpp::Parameter("Measurement_buffer_max_size", std::int64_t{1} << 40)},
    {"gate enabled w/ nonpositive threshold", rclcpp::Parameter("Gate_att_nis_threshold", 0.0)},
  };
  int n_checked = 0;
  for (const auto & c : cases) {
    std::vector<rclcpp::Parameter> ov = {c.p};
    if (std::string(c.label) == "gate enabled w/ nonpositive threshold") {
      ov.emplace_back("Gate_att_enable", true);
    }
    rclcpp::Node node("nam_param_invalid", with_overrides(ov));
    NamConfig cfg = NamConfig::ShippedDefaults();
    cfg.motion.lambda_v = 123.0;  // sentinel: must remain untouched on failure
    std::string err;
    EXPECT_FALSE(nam::load_nam_config_from_node(node, cfg, err)) << c.label;
    EXPECT_FALSE(err.empty()) << c.label;
    EXPECT_EQ(cfg.motion.lambda_v, 123.0) << "out modified on failure: " << c.label;
    ++n_checked;
  }
  std::cout << "NAM_A2A6C_PARAM_INVALID_CASES_REJECTED=" << n_checked << std::endl;
}

TEST(NamRosParameters, WrongTypeRejected)
{
  rclcpp::Node node(
    "nam_param_wrong_type",
    with_overrides({rclcpp::Parameter("Lambda_v", std::string("fast"))}));
  NamConfig cfg;
  std::string err;
  EXPECT_FALSE(nam::load_nam_config_from_node(node, cfg, err));
  EXPECT_NE(err.find("Lambda_v"), std::string::npos) << err;
}

TEST(NamRosParameters, LoadIsIdempotentOnSameNode)
{
  rclcpp::Node node("nam_param_twice");
  NamConfig a, b;
  std::string err;
  ASSERT_TRUE(nam::load_nam_config_from_node(node, a, err)) << err;
  ASSERT_TRUE(nam::load_nam_config_from_node(node, b, err)) << err;
  EXPECT_EQ(a.measurements.Sigma_pos_z, b.measurements.Sigma_pos_z);
}

TEST(NamRosParameters, AdapterDefaultsAndOverrides)
{
  {
    rclcpp::Node node("nam_adapter_defaults");
    NamRosAdapterConfig a;
    std::string err;
    ASSERT_TRUE(nam::load_nam_ros_adapter_config_from_node(node, a, err)) << err;
    EXPECT_EQ(a.world_frame_id, "odom");
    EXPECT_EQ(a.body_frame_id, "base_link");
    EXPECT_EQ(a.attitude_topic, "/payload/imu");
    EXPECT_EQ(a.position_xy_topic, "/EKFslam/external_position_xy");
    EXPECT_EQ(a.position_xyz_topic, "/EKFslam/external_position_xyz");
    EXPECT_EQ(a.altitude_topic, "/EKFslam/altitude");
    EXPECT_EQ(a.altitude_point_topic, "/EKFslam/navigation_altitude");
    EXPECT_EQ(a.velocity_world_topic, "/nam/velocity_world");
    EXPECT_EQ(a.odometry_topic, "/nam/odometry");
    EXPECT_EQ(a.enable_service, "/nam/enable");
    EXPECT_EQ(a.lifecycle_state_topic, "/nam/lifecycle_state");
    EXPECT_EQ(a.covariance_policy, nam::CovariancePolicy::Configured);
    EXPECT_EQ(a.empty_frame_policy, nam::EmptyFramePolicy::AllowEmpty);
#ifdef NAM_HAVE_MAVROS
    EXPECT_EQ(a.altitude_source, nam::AltitudeSource::MavrosRelative);
#else
    EXPECT_EQ(a.altitude_source, nam::AltitudeSource::PointStamped);
#endif
  }
  {
    rclcpp::Node node(
      "nam_adapter_overrides",
      with_overrides(
    {
      rclcpp::Parameter("World_frame_id", "map"),
      rclcpp::Parameter("Covariance_policy", "message"),
      rclcpp::Parameter("Empty_frame_policy", "reject"),
      rclcpp::Parameter("Altitude_source", "point_stamped"),
      rclcpp::Parameter("Odometry_topic", "/custom/odom"),
    }));
    NamRosAdapterConfig a;
    std::string err;
    ASSERT_TRUE(nam::load_nam_ros_adapter_config_from_node(node, a, err)) << err;
    EXPECT_EQ(a.world_frame_id, "map");
    EXPECT_EQ(a.covariance_policy, nam::CovariancePolicy::Message);
    EXPECT_EQ(a.empty_frame_policy, nam::EmptyFramePolicy::RejectEmpty);
    EXPECT_EQ(a.altitude_source, nam::AltitudeSource::PointStamped);
    EXPECT_EQ(a.odometry_topic, "/custom/odom");
  }
}

TEST(NamRosParameters, AdapterInvalidRejected)
{
  const std::vector<rclcpp::Parameter> bad = {
    rclcpp::Parameter("World_frame_id", "world"),
    rclcpp::Parameter("Body_frame_id", ""),
    rclcpp::Parameter("Covariance_policy", "magic"),
    rclcpp::Parameter("Empty_frame_policy", "maybe"),
    rclcpp::Parameter("Altitude_source", "rangefinder"),
    rclcpp::Parameter("Odometry_topic", ""),
    rclcpp::Parameter("Sensor_queue_depth", 0),
  };
  for (const auto & p : bad) {
    rclcpp::Node node("nam_adapter_invalid", with_overrides({p}));
    NamRosAdapterConfig a;
    std::string err;
    EXPECT_FALSE(nam::load_nam_ros_adapter_config_from_node(node, a, err))
      << p.get_name();
    EXPECT_FALSE(err.empty()) << p.get_name();
    // And through the combined loader (adapter keys are validated there too).
    NamConfig c;
    EXPECT_FALSE(nam::load_nam_config_from_node(node, c, err)) << p.get_name();
  }
}

TEST(NamRosParameters, RuntimeChangesRejectedByGuard)
{
  rclcpp::Node node("nam_param_guard");
  NamConfig cfg;
  std::string err;
  ASSERT_TRUE(nam::load_nam_config_from_node(node, cfg, err)) << err;
  auto handle = nam::install_nam_parameter_immutability_guard(node);
  ASSERT_NE(handle, nullptr);

  const auto r1 = node.set_parameter(rclcpp::Parameter("Sigma_att_x", 0.5));
  EXPECT_FALSE(r1.successful);
  EXPECT_NE(r1.reason.find("immutable"), std::string::npos) << r1.reason;
  EXPECT_EQ(node.get_parameter("Sigma_att_x").as_double(), 0.05);

  const auto r2 = node.set_parameter(rclcpp::Parameter("Velocity_aiding_enable", true));
  EXPECT_FALSE(r2.successful);
  EXPECT_FALSE(node.get_parameter("Velocity_aiding_enable").as_bool());

  const auto r3 = node.set_parameter(rclcpp::Parameter("World_frame_id", "map"));
  EXPECT_FALSE(r3.successful);

  // Batch of frozen keys: every entry rejected, values unchanged.
  const auto rb = node.set_parameters(
  {rclcpp::Parameter("Lambda_v", 0.4), rclcpp::Parameter("Lambda_omega", 0.1)});
  ASSERT_EQ(rb.size(), 2u);
  EXPECT_FALSE(rb[0].successful);
  EXPECT_FALSE(rb[1].successful);
  EXPECT_EQ(node.get_parameter("Lambda_v").as_double(), 0.0);
  EXPECT_EQ(node.get_parameter("Lambda_omega").as_double(), 0.0);

  // use_sim_time is a standard ROS parameter and must remain settable.
  const auto r4 = node.set_parameter(rclcpp::Parameter("use_sim_time", false));
  EXPECT_TRUE(r4.successful) << r4.reason;
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int rc = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return rc;
}
