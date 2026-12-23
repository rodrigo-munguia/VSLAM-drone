/**
 * NAM-A2a.6c: NamNode smoke tests with synthetic publishers on a
 * single-threaded executor (no Webots, no LocalSLAM).
 *
 * Synthetic truth: constant attitude, constant world velocity. All topics use
 * a private /nam_smoke prefix so the test cannot interact with a real stack.
 */

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <iostream>
#include <memory>
#include <thread>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <std_srvs/srv/set_bool.hpp>

#ifdef NAM_HAVE_MAVROS
#include <mavros_msgs/msg/altitude.hpp>
#endif

#include "nam_node.hpp"
#include "quaternion_math.hpp"

using namespace std::chrono_literals;

namespace
{

const char * kP = "/nam_smoke";

const double kT0 = 100.0;  // synthetic stamp origin [s]
const arma::vec::fixed<3> kP0({10.0, -5.0, 20.0});
const arma::vec::fixed<3> kV0({1.0, 0.5, -0.1});
// Attitude: yaw 0.6 rad, ROS XYZW below.
const double kYaw = 0.6;

builtin_interfaces::msg::Time stamp_at(double t_rel)
{
  const double t = kT0 + t_rel;
  builtin_interfaces::msg::Time s;
  s.sec = static_cast<int32_t>(std::floor(t));
  s.nanosec = static_cast<uint32_t>(std::llround((t - std::floor(t)) * 1e9));
  if (s.nanosec >= 1000000000u) {
    s.sec += 1;
    s.nanosec -= 1000000000u;
  }
  return s;
}

std::vector<rclcpp::Parameter> base_overrides()
{
  return {
    rclcpp::Parameter("Attitude_topic", std::string(kP) + "/imu"),
    rclcpp::Parameter("Position_xy_topic", std::string(kP) + "/xy"),
    rclcpp::Parameter("Position_xyz_topic", std::string(kP) + "/xyz"),
    rclcpp::Parameter("Altitude_topic", std::string(kP) + "/alt_mavros"),
    rclcpp::Parameter("Altitude_point_topic", std::string(kP) + "/alt_point"),
    rclcpp::Parameter("Velocity_world_topic", std::string(kP) + "/vel"),
    rclcpp::Parameter("Odometry_topic", std::string(kP) + "/odom"),
    rclcpp::Parameter("Lifecycle_state_topic", std::string(kP) + "/state"),
    rclcpp::Parameter("Enable_service", std::string(kP) + "/enable"),
    rclcpp::Parameter("Altitude_source", "point_stamped"),
    // Short, test-sized initialization windows (PROVISIONAL, test only).
    rclcpp::Parameter("Initialization_attitude_history_s", 1.0),
    rclcpp::Parameter("Initialization_attitude_history_min_samples", 5),
    rclcpp::Parameter("Initialization_attitude_history_min_span_s", 0.3),
    rclcpp::Parameter("Initialization_attitude_max_age_s", 0.2),
    rclcpp::Parameter("Initialization_position_history_s", 2.0),
    rclcpp::Parameter("Initialization_position_history_min_samples", 5),
    rclcpp::Parameter("Initialization_position_history_min_span_s", 0.5),
    rclcpp::Parameter("Initialization_position_max_age_s", 0.25),
    rclcpp::Parameter("Measurement_reorder_window_ms", 50.0),
    rclcpp::Parameter("Sigma_alpha", 0.05),
    rclcpp::Parameter("Sigma_accel", 0.2),
  };
}

rclcpp::NodeOptions options_with(std::vector<rclcpp::Parameter> extra = {})
{
  auto ov = base_overrides();
  for (auto & p : extra) {
    // Later entries win.
    ov.push_back(p);
  }
  rclcpp::NodeOptions o;
  o.parameter_overrides(ov);
  return o;
}

template<typename Pred>
bool spin_until(
  rclcpp::executors::SingleThreadedExecutor & ex, Pred pred,
  std::chrono::milliseconds timeout = 5000ms)
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    if (pred()) {
      return true;
    }
    ex.spin_some(5ms);
    std::this_thread::sleep_for(1ms);
  }
  return pred();
}

class SmokeRig
{
public:
  explicit SmokeRig(rclcpp::NodeOptions opts = options_with())
  {
    nam_ = std::make_shared<nam::NamNode>(opts);
    helper_ = std::make_shared<rclcpp::Node>("nam_smoke_helper");
    exec_.add_node(nam_);
    exec_.add_node(helper_);

    const auto qos = rclcpp::QoS(100);
    pub_imu_ = helper_->create_publisher<sensor_msgs::msg::Imu>(
      nam_->adapter_config().attitude_topic, qos);
    pub_xy_ = helper_->create_publisher<geometry_msgs::msg::PointStamped>(
      nam_->adapter_config().position_xy_topic, qos);
    pub_xyz_ = helper_->create_publisher<geometry_msgs::msg::PointStamped>(
      nam_->adapter_config().position_xyz_topic, qos);
    pub_alt_ = helper_->create_publisher<geometry_msgs::msg::PointStamped>(
      nam_->adapter_config().altitude_point_topic, qos);
    pub_vel_ = helper_->create_publisher<geometry_msgs::msg::TwistWithCovarianceStamped>(
      nam_->adapter_config().velocity_world_topic, qos);

    sub_odom_ = helper_->create_subscription<nav_msgs::msg::Odometry>(
      nam_->adapter_config().odometry_topic, rclcpp::QoS(1000),
      [this](const nav_msgs::msg::Odometry::ConstSharedPtr m) {odom_.push_back(*m);});
    sub_state_ = helper_->create_subscription<std_msgs::msg::UInt8>(
      nam_->adapter_config().lifecycle_state_topic,
      rclcpp::QoS(1).transient_local().reliable(),
      [this](const std_msgs::msg::UInt8::ConstSharedPtr m) {states_.push_back(m->data);});
    client_ = helper_->create_client<std_srvs::srv::SetBool>(
      nam_->adapter_config().enable_service);
  }

  bool wait_discovery(bool xyz_path = false)
  {
    return spin_until(
      exec_, [&]() {
        return pub_imu_->get_subscription_count() >= 1 &&
               (xyz_path ? pub_xyz_->get_subscription_count() >= 1
                         : (pub_xy_->get_subscription_count() >= 1 &&
                 pub_alt_->get_subscription_count() >= 1)) &&
               sub_odom_->get_publisher_count() >= 1 &&
               sub_state_->get_publisher_count() >= 1 && client_->service_is_ready();
      }, 15000ms);
  }

  static sensor_msgs::msg::Imu imu_at(double t_rel)
  {
    sensor_msgs::msg::Imu m;
    m.header.stamp = stamp_at(t_rel);
    m.header.frame_id = "base_link";
    m.orientation.z = std::sin(0.5 * kYaw);
    m.orientation.w = std::cos(0.5 * kYaw);
    m.orientation_covariance[0] = 0.0;
    return m;
  }

  static arma::vec::fixed<3> truth_p(double t_rel) {return kP0 + kV0 * t_rel;}

  static geometry_msgs::msg::PointStamped point_at(double t_rel, bool with_z = true)
  {
    const auto p = truth_p(t_rel);
    geometry_msgs::msg::PointStamped m;
    m.header.stamp = stamp_at(t_rel);
    m.header.frame_id = "odom";
    m.point.x = p(0);
    m.point.y = p(1);
    m.point.z = with_z ? p(2) : 0.0;
    return m;
  }

  // Publish one acquisition tick and wait until the node has received it.
  // IMU every 20 ms; XY(+alt) every 100 ms (xyz path: XYZ instead).
  void tick(double t_rel, bool xyz_path = false)
  {
    const auto before = nam_->counters();
    std::uint64_t exp_att = before.attitude.received + 1, exp_xy = before.position_xy.received,
      exp_xyz = before.position_xyz.received, exp_alt = before.altitude.received;
    pub_imu_->publish(imu_at(t_rel));
    const bool pos_tick = std::fmod(std::round(t_rel * 1000.0), 100.0) == 0.0;
    if (pos_tick) {
      if (xyz_path) {
        pub_xyz_->publish(point_at(t_rel));
        ++exp_xyz;
      } else {
        pub_xy_->publish(point_at(t_rel));
        pub_alt_->publish(point_at(t_rel));
        ++exp_xy;
        ++exp_alt;
      }
    }
    ASSERT_TRUE(
      spin_until(
        exec_, [&]() {
          const auto & c = nam_->counters();
          return c.attitude.received >= exp_att && c.position_xy.received >= exp_xy &&
          c.position_xyz.received >= exp_xyz && c.altitude.received >= exp_alt;
        })) << "node did not receive tick at t=" << t_rel;
  }

  bool call_enable(bool value, std_srvs::srv::SetBool::Response & out)
  {
    auto req = std::make_shared<std_srvs::srv::SetBool::Request>();
    req->data = value;
    auto fut = client_->async_send_request(req);
    if (!spin_until(exec_, [&]() {return fut.wait_for(0ms) == std::future_status::ready;})) {
      return false;
    }
    out = *fut.get();
    return true;
  }

  void settle(std::chrono::milliseconds d = 100ms)
  {
    const auto end = std::chrono::steady_clock::now() + d;
    while (std::chrono::steady_clock::now() < end) {
      exec_.spin_some(5ms);
      std::this_thread::sleep_for(1ms);
    }
  }

  std::shared_ptr<nam::NamNode> nam_;
  std::shared_ptr<rclcpp::Node> helper_;
  rclcpp::executors::SingleThreadedExecutor exec_;

  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_imu_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr pub_xy_, pub_xyz_, pub_alt_;
  rclcpp::Publisher<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr pub_vel_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr sub_state_;
  rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr client_;

  std::vector<nav_msgs::msg::Odometry> odom_;
  std::vector<std::uint8_t> states_;
};

double stamp_s(const builtin_interfaces::msg::Time & t)
{
  return static_cast<double>(t.sec) + 1e-9 * static_cast<double>(t.nanosec);
}

}  // namespace

TEST(NamRosSmoke, ActivateThenOdometryXyAltitudePath)
{
  SmokeRig rig;
  ASSERT_TRUE(rig.wait_discovery());
  // Initial lifecycle state is published (transient local): Collecting.
  ASSERT_TRUE(spin_until(rig.exec_, [&]() {return !rig.states_.empty();}));
  EXPECT_EQ(rig.states_.back(), 0);

  // Phase A: 1.5 s of pre-activation history.
  for (int i = 0; i <= 75; ++i) {
    rig.tick(0.02 * i);
  }
  rig.settle();
  EXPECT_TRUE(rig.odom_.empty()) << "no odometry before activation";
  EXPECT_EQ(rig.nam_->lifecycle().phase(), nam::LifecyclePhase::Collecting);
  EXPECT_EQ(rig.nam_->counters().odometry_published, 0u);

  // Activate. No implicit flush: pending epochs inside the 50 ms window stay.
  const auto pending_before = rig.nam_->lifecycle().buffer().pending_size();
  std_srvs::srv::SetBool::Response resp;
  ASSERT_TRUE(rig.call_enable(true, resp));
  EXPECT_TRUE(resp.success) << resp.message;
  std::cout << "NAM_A2A6C_SMOKE_ENABLE_MSG=" << resp.message << std::endl;
  EXPECT_GE(rig.nam_->lifecycle().buffer().pending_size(), 1u);
  EXPECT_EQ(rig.nam_->lifecycle().buffer().pending_size(), pending_before)
    << "activation must not flush the reorder buffer";
  const bool init_now = rig.nam_->lifecycle().is_initialized();

  // Phase B: continue; initialization (if pending) commits on a later submit.
  for (int i = 76; i <= 150; ++i) {
    rig.tick(0.02 * i);
  }
  rig.settle();

  ASSERT_TRUE(rig.nam_->lifecycle().is_initialized());
  EXPECT_FALSE(rig.odom_.empty());
  ASSERT_TRUE(spin_until(rig.exec_, [&]() {return rig.states_.back() == 2;}));
  // Lifecycle state sequence is monotonic 0 → (1) → 2.
  for (size_t i = 1; i < rig.states_.size(); ++i) {
    EXPECT_GE(rig.states_[i], rig.states_[i - 1]);
  }

  // Odometry content.
  double max_pos_err = 0.0, max_vel_err = 0.0, max_yaw_err = 0.0;
  double prev_stamp = -1.0;
  for (const auto & o : rig.odom_) {
    EXPECT_EQ(o.header.frame_id, "odom");
    EXPECT_EQ(o.child_frame_id, "base_link");
    const double t = stamp_s(o.header.stamp);
    EXPECT_GE(t, prev_stamp);  // non-decreasing
    prev_stamp = t;
    const double tr = t - kT0;
    max_pos_err = std::max(max_pos_err, std::abs(o.pose.pose.position.x - SmokeRig::truth_p(tr)(0)));
    max_pos_err = std::max(max_pos_err, std::abs(o.pose.pose.position.y - SmokeRig::truth_p(tr)(1)));
    max_pos_err = std::max(max_pos_err, std::abs(o.pose.pose.position.z - SmokeRig::truth_p(tr)(2)));
    // v_B = R^T v_W for yaw kYaw.
    const double c = std::cos(kYaw), s = std::sin(kYaw);
    const double vbx = c * kV0(0) + s * kV0(1);
    const double vby = -s * kV0(0) + c * kV0(1);
    max_vel_err = std::max(max_vel_err, std::abs(o.twist.twist.linear.x - vbx));
    max_vel_err = std::max(max_vel_err, std::abs(o.twist.twist.linear.y - vby));
    max_vel_err = std::max(max_vel_err, std::abs(o.twist.twist.linear.z - kV0(2)));
    const double yaw = 2.0 * std::atan2(o.pose.pose.orientation.z, o.pose.pose.orientation.w);
    max_yaw_err = std::max(max_yaw_err, std::abs(yaw - kYaw));
    for (double v : o.pose.covariance) {
      ASSERT_TRUE(std::isfinite(v));
    }
    EXPECT_GT(o.pose.covariance[0], 0.0);
  }
  EXPECT_LT(max_pos_err, 0.05);
  EXPECT_LT(max_vel_err, 0.05);
  EXPECT_LT(max_yaw_err, 0.02);
  // Last odometry stamp is at most the latest acquisition stamp.
  EXPECT_LE(prev_stamp, kT0 + 3.0 + 1e-6);

  const auto & life = rig.nam_->lifecycle();
  std::cout << "NAM_A2A6C_SMOKE_INIT_NOW=" << init_now
            << " T0_S=" << (life.initialization_timestamp() * 1e-9 - kT0)
            << " ODOM_COUNT=" << rig.odom_.size()
            << " MAX_POS_ERR=" << max_pos_err << " MAX_VEL_ERR=" << max_vel_err
            << " MAX_YAW_ERR=" << max_yaw_err << std::endl;

  // Re-enable is idempotent.
  ASSERT_TRUE(rig.call_enable(true, resp));
  EXPECT_TRUE(resp.success);
  EXPECT_NE(resp.message.find("already"), std::string::npos) << resp.message;

  // Disable unsupported.
  ASSERT_TRUE(rig.call_enable(false, resp));
  EXPECT_FALSE(resp.success);
  EXPECT_NE(resp.message.find("unsupported"), std::string::npos);
  EXPECT_EQ(rig.nam_->counters().unsupported_disable_requests, 1u);

  // Subscription selection for path mode 1: no XYZ subscriber.
  EXPECT_EQ(rig.pub_xyz_->get_subscription_count(), 0u);
  EXPECT_EQ(rig.pub_vel_->get_subscription_count(), 0u);
}

TEST(NamRosSmoke, ActivationBeforeHistoryStaysPendingThenInitializes)
{
  SmokeRig rig;
  ASSERT_TRUE(rig.wait_discovery());
  for (int i = 0; i <= 5; ++i) {  // 0.1 s: far too little history
    rig.tick(0.02 * i);
  }
  std_srvs::srv::SetBool::Response resp;
  ASSERT_TRUE(rig.call_enable(true, resp));
  EXPECT_TRUE(resp.success) << resp.message;
  EXPECT_NE(resp.message.find("pending"), std::string::npos) << resp.message;
  EXPECT_EQ(rig.nam_->lifecycle().phase(), nam::LifecyclePhase::ActivationPending);
  ASSERT_TRUE(spin_until(rig.exec_, [&]() {return rig.states_.back() == 1;}));
  EXPECT_TRUE(rig.odom_.empty());

  for (int i = 6; i <= 125; ++i) {
    rig.tick(0.02 * i);
  }
  rig.settle();
  ASSERT_TRUE(rig.nam_->lifecycle().is_initialized());
  ASSERT_FALSE(rig.odom_.empty());
  ASSERT_TRUE(spin_until(rig.exec_, [&]() {return rig.states_.back() == 2;}));
  // Sequence 0 → 1 → 2 without regressions. The initial 0 is transient-local
  // and a late-joining subscriber may only see the latest retained sample, so
  // require the observed pending (1) and initialized (2) states.
  EXPECT_NE(std::find(rig.states_.begin(), rig.states_.end(), 1), rig.states_.end());
  EXPECT_NE(std::find(rig.states_.begin(), rig.states_.end(), 2), rig.states_.end());
  for (size_t i = 1; i < rig.states_.size(); ++i) {
    EXPECT_GE(rig.states_[i], rig.states_[i - 1]);
  }
  // First odometry stamp is the estimator clock, after t0 (published on commit).
  EXPECT_GE(stamp_s(rig.odom_.front().header.stamp) * 1e9,
    static_cast<double>(rig.nam_->lifecycle().initialization_timestamp()));
}

TEST(NamRosSmoke, ActivateThenOdometryXyzPath)
{
  SmokeRig rig(options_with({rclcpp::Parameter("Position_initialization_mode", 0)}));
  ASSERT_TRUE(rig.wait_discovery(true));
  for (int i = 0; i <= 75; ++i) {
    rig.tick(0.02 * i, true);
  }
  std_srvs::srv::SetBool::Response resp;
  ASSERT_TRUE(rig.call_enable(true, resp));
  EXPECT_TRUE(resp.success) << resp.message;
  for (int i = 76; i <= 125; ++i) {
    rig.tick(0.02 * i, true);
  }
  rig.settle();
  ASSERT_TRUE(rig.nam_->lifecycle().is_initialized());
  ASSERT_FALSE(rig.odom_.empty());
  const auto & o = rig.odom_.back();
  const double tr = stamp_s(o.header.stamp) - kT0;
  EXPECT_NEAR(o.pose.pose.position.z, SmokeRig::truth_p(tr)(2), 0.05);
  EXPECT_EQ(rig.pub_xy_->get_subscription_count(), 0u);
  EXPECT_EQ(rig.pub_alt_->get_subscription_count(), 0u);
  EXPECT_GT(rig.nam_->counters().position_xyz.submitted, 0u);
  EXPECT_EQ(rig.nam_->counters().position_xy.received, 0u);
}

TEST(NamRosSmoke, VelocityAidingSubscribesOnlyWhenEnabled)
{
  SmokeRig rig(options_with({rclcpp::Parameter("Velocity_aiding_enable", true)}));
  ASSERT_TRUE(rig.wait_discovery());
  ASSERT_TRUE(
    spin_until(rig.exec_, [&]() {return rig.pub_vel_->get_subscription_count() >= 1;}));
  geometry_msgs::msg::TwistWithCovarianceStamped v;
  v.header.stamp = stamp_at(0.0);
  v.header.frame_id = "base_link";  // wrong: body-frame twists are rejected
  v.twist.twist.linear.x = 1.0;
  rig.pub_vel_->publish(v);
  ASSERT_TRUE(
    spin_until(rig.exec_, [&]() {return rig.nam_->counters().velocity.received >= 1;}));
  EXPECT_EQ(rig.nam_->counters().velocity.frame_mismatch, 1u);
  v.header.frame_id = "odom";
  v.header.stamp = stamp_at(0.1);
  rig.pub_vel_->publish(v);
  ASSERT_TRUE(
    spin_until(rig.exec_, [&]() {return rig.nam_->counters().velocity.received >= 2;}));
  EXPECT_EQ(rig.nam_->counters().velocity.submitted, 1u);
}

TEST(NamRosSmoke, InvalidMessagesAreCountedNotSubmitted)
{
  SmokeRig rig;
  ASSERT_TRUE(rig.wait_discovery());

  auto bad = SmokeRig::imu_at(0.0);
  bad.header.frame_id = "wrong_frame";
  rig.pub_imu_->publish(bad);

  auto nan_q = SmokeRig::imu_at(0.02);
  nan_q.orientation.x = std::nan("");
  rig.pub_imu_->publish(nan_q);

  auto unavailable = SmokeRig::imu_at(0.04);
  unavailable.orientation_covariance[0] = -1.0;
  rig.pub_imu_->publish(unavailable);

  auto zero_q = SmokeRig::imu_at(0.06);
  zero_q.orientation.z = 0;
  zero_q.orientation.w = 0;
  rig.pub_imu_->publish(zero_q);

  auto bad_pt = SmokeRig::point_at(0.0);
  bad_pt.header.frame_id = "map";
  rig.pub_xy_->publish(bad_pt);

  ASSERT_TRUE(
    spin_until(
      rig.exec_, [&]() {
        return rig.nam_->counters().attitude.received >= 4 &&
        rig.nam_->counters().position_xy.received >= 1;
      }));
  const auto & c = rig.nam_->counters();
  EXPECT_EQ(c.attitude.frame_mismatch, 1u);
  EXPECT_EQ(c.attitude.non_finite, 1u);
  EXPECT_EQ(c.attitude.orientation_unavailable, 1u);
  EXPECT_EQ(c.attitude.invalid_quaternion, 1u);
  EXPECT_EQ(c.position_xy.frame_mismatch, 1u);
  EXPECT_EQ(c.attitude.submitted, 0u);
  EXPECT_EQ(c.position_xy.submitted, 0u);
  EXPECT_EQ(c.total_conversion_rejected(), 5u);
  EXPECT_EQ(rig.nam_->lifecycle().buffer().diagnostics().received, 0u);
}

TEST(NamRosSmoke, DuplicateStampRejectedByBufferIdentity)
{
  SmokeRig rig;
  ASSERT_TRUE(rig.wait_discovery());
  rig.pub_imu_->publish(SmokeRig::imu_at(0.0));
  rig.pub_imu_->publish(SmokeRig::imu_at(0.0));  // same (source, stamp)
  ASSERT_TRUE(
    spin_until(rig.exec_, [&]() {return rig.nam_->counters().attitude.received >= 2;}));
  EXPECT_EQ(rig.nam_->counters().attitude.submitted, 1u);
  EXPECT_EQ(rig.nam_->counters().attitude.buffer_duplicate, 1u);
}

TEST(NamRosSmoke, BackwardClockJumpLatchesFaultAndRejectsSensors)
{
  SmokeRig rig;
  ASSERT_TRUE(rig.wait_discovery());
  rig.pub_imu_->publish(SmokeRig::imu_at(0.0));
  ASSERT_TRUE(
    spin_until(rig.exec_, [&]() {return rig.nam_->counters().attitude.submitted >= 1;}));
  EXPECT_FALSE(rig.nam_->clock_fault());

  // Forward jump: no fault.
  rcl_time_jump_t fwd{};
  fwd.clock_change = RCL_ROS_TIME_NO_CHANGE;
  fwd.delta.nanoseconds = 5000000000LL;
  rig.nam_->on_clock_jump(fwd);
  EXPECT_FALSE(rig.nam_->clock_fault());

  rcl_time_jump_t back{};
  back.clock_change = RCL_ROS_TIME_NO_CHANGE;
  back.delta.nanoseconds = -2000000000LL;
  rig.nam_->on_clock_jump(back);
  EXPECT_TRUE(rig.nam_->clock_fault());

  rig.pub_imu_->publish(SmokeRig::imu_at(0.5));
  ASSERT_TRUE(
    spin_until(rig.exec_, [&]() {return rig.nam_->counters().attitude.received >= 2;}));
  EXPECT_EQ(rig.nam_->counters().attitude.submitted, 1u);
  EXPECT_EQ(rig.nam_->counters().attitude.clock_fault_rejected, 1u);

  std_srvs::srv::SetBool::Response resp;
  ASSERT_TRUE(rig.call_enable(true, resp));
  EXPECT_FALSE(resp.success);
  EXPECT_NE(resp.message.find("clock fault"), std::string::npos) << resp.message;
}

TEST(NamRosSmoke, InvalidParametersThrowAtConstruction)
{
  EXPECT_THROW(
    nam::NamNode(options_with({rclcpp::Parameter("Sigma_pos_x", -1.0)})),
    std::runtime_error);
  EXPECT_THROW(
    nam::NamNode(options_with({rclcpp::Parameter("World_frame_id", "world")})),
    std::runtime_error);
}

TEST(NamRosSmoke, ParametersImmutableOnRunningNode)
{
  SmokeRig rig;
  const auto r = rig.nam_->set_parameter(rclcpp::Parameter("Sigma_att_x", 0.2));
  EXPECT_FALSE(r.successful);
  EXPECT_EQ(rig.nam_->config().measurements.Sigma_att_x, 0.05);
}

#ifdef NAM_HAVE_MAVROS
TEST(NamRosSmoke, MavrosAltitudeRelativeIsNavigationZ)
{
  SmokeRig rig(options_with({rclcpp::Parameter("Altitude_source", "mavros_relative")}));
  auto pub = rig.helper_->create_publisher<mavros_msgs::msg::Altitude>(
    rig.nam_->adapter_config().altitude_topic, rclcpp::QoS(10));
  auto pub_pt = rig.pub_alt_;  // PointStamped topic must have no node subscriber
  ASSERT_TRUE(
    spin_until(
      rig.exec_, [&]() {
        return pub->get_subscription_count() >= 1 && rig.pub_imu_->get_subscription_count() >= 1;
      }, 15000ms));
  EXPECT_EQ(pub_pt->get_subscription_count(), 0u);

  mavros_msgs::msg::Altitude m;
  m.header.stamp = stamp_at(0.0);
  m.relative = 3.0f;
  m.bottom_clearance = 1.0f;  // rangefinder must be ignored
  pub->publish(m);
  ASSERT_TRUE(
    spin_until(rig.exec_, [&]() {return rig.nam_->counters().altitude.received >= 1;}));
  EXPECT_EQ(rig.nam_->counters().altitude.submitted, 1u);
}
#endif

// §39.2 Instantaneous Mode 0: coherent attitude+position; no historical windows.
TEST(NamRosSmoke, InstantaneousInitializationMode)
{
  SmokeRig rig(
    options_with({
      rclcpp::Parameter("Initialization_mode", 0),
      rclcpp::Parameter("Position_initialization_mode", 0),
      rclcpp::Parameter("Initialization_sync_tolerance_ms", 50.0),
      // Keep historical readiness valid but unreachable for Mode 0; historical
      // uncertainty must not affect instantaneous P_vv.
      rclcpp::Parameter("Initialization_attitude_history_min_samples", 50),
      rclcpp::Parameter("Initialization_position_history_min_samples", 50),
      rclcpp::Parameter("Sigma_init_att_historical_x", 9.0),
      rclcpp::Parameter("Sigma_init_v_historical", 9.0),
    }));
  ASSERT_TRUE(rig.wait_discovery(true));

  // Two coherent XYZ+attitude samples within sync tolerance.
  for (double t : {0.0, 0.02}) {
    rig.pub_imu_->publish(SmokeRig::imu_at(t));
    rig.pub_xyz_->publish(SmokeRig::point_at(t));
  }
  ASSERT_TRUE(
    spin_until(
      rig.exec_, [&]() {
        return rig.nam_->counters().attitude.submitted >= 2 &&
               rig.nam_->counters().position_xyz.submitted >= 2;
      }));

  EXPECT_TRUE(rig.odom_.empty());
  std_srvs::srv::SetBool::Response resp;
  ASSERT_TRUE(rig.call_enable(true, resp));
  EXPECT_TRUE(resp.success) << resp.message;

  // Advance past reorder window so the latest coherent epoch finalizes.
  // Publish only attitude (no position) so the first post-init step is a
  // rate-limited or accepted attitude without strongly rewriting P_vv.
  for (int i = 2; i <= 6; ++i) {
    const double t = 0.02 * i;
    rig.pub_imu_->publish(SmokeRig::imu_at(t));
    ASSERT_TRUE(
      spin_until(
        rig.exec_,
        [&]() {
          return rig.nam_->counters().attitude.received >=
                 static_cast<std::uint64_t>(i + 1);
        }));
    if (rig.nam_->lifecycle().is_initialized()) {
      break;
    }
  }
  rig.settle();

  ASSERT_TRUE(rig.nam_->lifecycle().is_initialized());
  EXPECT_FALSE(rig.odom_.empty());
  // Instantaneous Mode 0 uses Sigma_init_v_unobserved², not historical σ.
  const double pvv = rig.nam_->lifecycle().covariance()(10, 10);
  const double expect_unobs =
    rig.nam_->config().initialization.Sigma_init_v_unobserved *
    rig.nam_->config().initialization.Sigma_init_v_unobserved;
  const double expect_hist =
    rig.nam_->config().historical_uncertainty.Sigma_init_v_historical *
    rig.nam_->config().historical_uncertainty.Sigma_init_v_historical;
  EXPECT_LT(std::abs(pvv - expect_unobs), 0.5)
    << "P_vv should remain near unobserved init variance";
  EXPECT_GT(std::abs(pvv - expect_hist), 50.0)
    << "historical velocity uncertainty must not dominate Mode 0 P_vv";
  // Physical velocity error for a moving vehicle is ||0 - v_true||; the filter
  // state itself starts at ~0 and may drift slightly after the first predict.
  EXPECT_LT(arma::norm(rig.nam_->lifecycle().state().velocity_world()), 0.5);
  std::cout << "NAM_A2A6C_SMOKE_INST_T0_S="
            << (rig.nam_->lifecycle().initialization_timestamp() * 1e-9 - kT0)
            << " PVV=" << pvv << " ODOM=" << rig.odom_.size() << std::endl;
}

// §39.6: use_sim_time — acquisition stamps preserved; paused clock does not
// invent estimator progress (acquisition-driven watermark only).
TEST(NamRosSmoke, UseSimTimePreservesAcquisitionStamps)
{
  auto opts = options_with({rclcpp::Parameter("use_sim_time", true)});
  // Construct helper clock publisher first so /clock exists before the node.
  auto clock_node = std::make_shared<rclcpp::Node>("nam_smoke_clock");
  auto clock_pub = clock_node->create_publisher<rosgraph_msgs::msg::Clock>(
    "/clock", rclcpp::QoS(1).best_effort());

  SmokeRig rig(opts);
  rig.exec_.add_node(clock_node);

  // Drive sim time forward while publishing sensors.
  auto set_clock = [&](double t_s) {
    rosgraph_msgs::msg::Clock c;
    c.clock.sec = static_cast<int32_t>(std::floor(t_s));
    c.clock.nanosec =
      static_cast<uint32_t>(std::llround((t_s - std::floor(t_s)) * 1e9));
    clock_pub->publish(c);
    rig.settle(20ms);
  };

  set_clock(kT0);
  ASSERT_TRUE(rig.wait_discovery());

  for (int i = 0; i <= 80; ++i) {
    const double t_rel = 0.02 * i;
    set_clock(kT0 + t_rel);
    rig.tick(t_rel);
  }
  std_srvs::srv::SetBool::Response resp;
  ASSERT_TRUE(rig.call_enable(true, resp));
  EXPECT_TRUE(resp.success) << resp.message;

  for (int i = 81; i <= 120; ++i) {
    const double t_rel = 0.02 * i;
    set_clock(kT0 + t_rel);
    rig.tick(t_rel);
  }
  rig.settle();
  ASSERT_TRUE(rig.nam_->lifecycle().is_initialized());
  ASSERT_FALSE(rig.odom_.empty());

  // Odometry stamps equal committed acquisition times (not wall / ROS now).
  for (const auto & o : rig.odom_) {
    const double t = stamp_s(o.header.stamp);
    EXPECT_GE(t, kT0);
    EXPECT_LE(t, kT0 + 2.5);
  }
  const auto est_before = rig.nam_->lifecycle().estimator_timestamp();
  const auto odom_n = rig.odom_.size();

  // Pause: hold /clock fixed; no new sensors → no fabricated estimator progress.
  set_clock(kT0 + 2.4);
  rig.settle(200ms);
  EXPECT_EQ(rig.nam_->lifecycle().estimator_timestamp(), est_before);
  EXPECT_EQ(rig.odom_.size(), odom_n);
  std::cout << "NAM_A2A6C_SMOKE_SIMTIME_EST_NS=" << est_before
            << " ODOM=" << odom_n << std::endl;
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int rc = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return rc;
}
