/**
 * VSLAM-LS-INIT-A7vb: deferred worker reinit must not wipe Mode 1/2 history
 * accumulated after explicit reset while estimation is disabled.
 */

#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>

#include "localslam_component.hpp"
#include "localslam_types.hpp"

namespace localslam
{

class DeferredReinitHistoryHarnessA7vb
{
public:
  static std::shared_ptr<EKFslam> make_node(const std::string & init_mode)
  {
    rclcpp::NodeOptions opts;
    opts.append_parameter_override("Initialization_mode", init_mode);
    opts.append_parameter_override("Sensor_input_mode", std::string("legacy"));
    opts.append_parameter_override("Calibration_source", std::string("yaml"));
    opts.append_parameter_override("Visual_update", false);
    opts.append_parameter_override("Altitude_update", false);
    opts.append_parameter_override("Speed_update", false);
    opts.append_parameter_override("Attitude_update", true);
    opts.append_parameter_override("Initialization_attitude_history_s", 1.0);
    opts.append_parameter_override("Initialization_attitude_history_min_samples", 10);
    opts.append_parameter_override("Initialization_attitude_max_age_s", 0.1);
    opts.append_parameter_override("Initialization_xy_history_s", 2.0);
    opts.append_parameter_override("Initialization_xy_history_min_samples", 5);
    opts.append_parameter_override("Initialization_xy_max_age_s", 0.3);
    opts.append_parameter_override("Initialization_aiding_duration_s", 3.0);
    return std::make_shared<EKFslam>(opts);
  }

  static void reset(EKFslam & n) { n.request_ekf_reinit(); }

  static void set_running(EKFslam & n, bool on) { n.set_ekf_steps_running(on); }

  static bool reinit_pending(EKFslam & n)
  {
    std::lock_guard<std::mutex> lock(n.mutex_init_system);
    return n.re_init_sys;
  }

  static void push_attitude(EKFslam & n, int64_t t_ns, double yaw)
  {
    DATA dat;
    dat.data_type = "attitude";
    dat.att.roll = 0.01f;
    dat.att.pitch = 0.02f;
    dat.att.yaw = static_cast<float>(yaw);
    dat.att.time_ns.ns = t_ns;
    dat.att.time_ns.valid = true;
    dat.time_ns = dat.att.time_ns;
    n.maybe_record_attitude_history(dat);
  }

  static void push_xy(EKFslam & n, int64_t t_ns, double x, double y)
  {
    n.maybe_record_external_xy_history(x, y, t_ns);
  }

  static void fill_attitude_history(EKFslam & n, int64_t t0_ns, int n_samples)
  {
    // Dense samples covering ~1 s ending at t0_ns (matches history window).
    for (int i = 0; i < n_samples; ++i) {
      const double frac = static_cast<double>(i) / static_cast<double>(n_samples - 1);
      const int64_t t = t0_ns - static_cast<int64_t>((1.0 - frac) * 1'000'000'000LL);
      push_attitude(n, t, 0.1 + 0.001 * i);
    }
  }

  static void fill_xy_history(EKFslam & n, int64_t t0_ns, int n_samples)
  {
    for (int i = 0; i < n_samples; ++i) {
      const double frac = static_cast<double>(i) / static_cast<double>(n_samples - 1);
      const int64_t t = t0_ns - static_cast<int64_t>((1.5 - 1.5 * frac) * 1'000'000'000LL);
      push_xy(n, t, 0.01 * i, -0.02 * i);
    }
  }

  static std::size_t attitude_n(EKFslam & n)
  {
    return n.attitude_history_buffer_.snapshot().size();
  }

  static std::size_t xy_n(EKFslam & n)
  {
    return n.external_xy_history_buffer_.snapshot().size();
  }

  static bool wait_init(EKFslam & n, std::chrono::milliseconds budget)
  {
    const auto deadline = std::chrono::steady_clock::now() + budget;
    while (std::chrono::steady_clock::now() < deadline) {
      if (n.estimator_ref_published_valid_ && n.estimator_epoch_id_ >= 1) {
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return n.estimator_ref_published_valid_ && n.estimator_epoch_id_ >= 1;
  }

  static uint64_t epoch(EKFslam & n) { return n.estimator_epoch_id_; }

  static bool ref_valid(EKFslam & n) { return n.estimator_ref_published_valid_; }
};

}  // namespace localslam

namespace
{

using localslam::DeferredReinitHistoryHarnessA7vb;
using Harness = DeferredReinitHistoryHarnessA7vb;

class DeferredReinitHistoryA7vb : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }

  void TearDown() override
  {
    if (node_) {
      // Leave the inner EKF_LOOP while(ekf_steps_loop_run) before join.
      Harness::set_running(*node_, false);
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    node_.reset();
  }

  std::shared_ptr<localslam::EKFslam> node_;
};

TEST_F(DeferredReinitHistoryA7vb, Mode1PreservesHistoryThroughDeferredReinit)
{
  node_ = Harness::make_node("historical_attitude");
  ASSERT_FALSE(Harness::reinit_pending(*node_));
  ASSERT_EQ(Harness::attitude_n(*node_), 0u);

  Harness::set_running(*node_, false);
  Harness::reset(*node_);
  ASSERT_TRUE(Harness::reinit_pending(*node_));
  EXPECT_EQ(Harness::attitude_n(*node_), 0u);

  const int64_t t0 = 445'892'343'000LL;
  Harness::fill_attitude_history(*node_, t0, 20);
  ASSERT_GE(Harness::attitude_n(*node_), 10u);
  const auto n_before = Harness::attitude_n(*node_);

  Harness::set_running(*node_, true);
  ASSERT_TRUE(Harness::wait_init(*node_, std::chrono::seconds(2)))
    << "historical C1 init should succeed without fallback after deferred reinit";
  EXPECT_GE(Harness::attitude_n(*node_), n_before)
    << "deferred worker reinit must not clear post-reset pre-enable history";
  EXPECT_FALSE(Harness::reinit_pending(*node_));
  EXPECT_GE(Harness::epoch(*node_), 1u);
}

TEST_F(DeferredReinitHistoryA7vb, Mode2PreservesAttitudeAndXyHistory)
{
  node_ = Harness::make_node("navigation_aided");
  Harness::set_running(*node_, false);
  Harness::reset(*node_);
  ASSERT_TRUE(Harness::reinit_pending(*node_));

  const int64_t t0 = 445'892'343'000LL;
  Harness::fill_attitude_history(*node_, t0, 20);
  Harness::fill_xy_history(*node_, t0, 12);
  ASSERT_GE(Harness::attitude_n(*node_), 10u);
  ASSERT_GE(Harness::xy_n(*node_), 5u);
  const auto att_n = Harness::attitude_n(*node_);
  const auto xy_n = Harness::xy_n(*node_);

  Harness::set_running(*node_, true);
  ASSERT_TRUE(Harness::wait_init(*node_, std::chrono::seconds(2)));
  EXPECT_GE(Harness::attitude_n(*node_), att_n);
  EXPECT_GE(Harness::xy_n(*node_), xy_n);
  EXPECT_FALSE(Harness::reinit_pending(*node_));
}

TEST_F(DeferredReinitHistoryA7vb, ResetIsolatesPreviousEpochHistory)
{
  node_ = Harness::make_node("historical_attitude");
  Harness::set_running(*node_, false);

  Harness::fill_attitude_history(*node_, 100'000'000'000LL, 15);
  ASSERT_GE(Harness::attitude_n(*node_), 10u);

  Harness::reset(*node_);
  EXPECT_EQ(Harness::attitude_n(*node_), 0u)
    << "explicit reset must clear previous-epoch history";
  EXPECT_TRUE(Harness::reinit_pending(*node_));

  Harness::fill_attitude_history(*node_, 200'000'000'000LL, 20);
  ASSERT_GE(Harness::attitude_n(*node_), 10u);

  Harness::set_running(*node_, true);
  ASSERT_TRUE(Harness::wait_init(*node_, std::chrono::seconds(2)));
}

TEST_F(DeferredReinitHistoryA7vb, RepeatedResetClearsBetweenEpochs)
{
  node_ = Harness::make_node("historical_attitude");
  Harness::set_running(*node_, false);

  Harness::reset(*node_);
  Harness::fill_attitude_history(*node_, 300'000'000'000LL, 20);
  Harness::set_running(*node_, true);
  ASSERT_TRUE(Harness::wait_init(*node_, std::chrono::seconds(2)));
  const auto epoch1 = Harness::epoch(*node_);

  Harness::set_running(*node_, false);
  Harness::reset(*node_);
  EXPECT_EQ(Harness::attitude_n(*node_), 0u);
  EXPECT_FALSE(Harness::ref_valid(*node_));

  Harness::fill_attitude_history(*node_, 400'000'000'000LL, 20);
  Harness::set_running(*node_, true);
  ASSERT_TRUE(Harness::wait_init(*node_, std::chrono::seconds(2)));
  EXPECT_GT(Harness::epoch(*node_), epoch1);
}

TEST_F(DeferredReinitHistoryA7vb, PauseResumeDoesNotClearHistoryOrReinit)
{
  node_ = Harness::make_node("historical_attitude");
  Harness::set_running(*node_, false);
  Harness::reset(*node_);
  const int64_t t0 = 500'000'000'000LL;
  Harness::fill_attitude_history(*node_, t0, 20);
  Harness::set_running(*node_, true);
  ASSERT_TRUE(Harness::wait_init(*node_, std::chrono::seconds(2)));
  const auto epoch = Harness::epoch(*node_);
  const auto n = Harness::attitude_n(*node_);

  Harness::set_running(*node_, false);
  EXPECT_FALSE(Harness::reinit_pending(*node_));
  EXPECT_EQ(Harness::attitude_n(*node_), n);

  Harness::set_running(*node_, true);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  EXPECT_FALSE(Harness::reinit_pending(*node_));
  EXPECT_EQ(Harness::attitude_n(*node_), n);
  EXPECT_EQ(Harness::epoch(*node_), epoch);
}

TEST_F(DeferredReinitHistoryA7vb, Mode0LegacyDoesNotRequireHistory)
{
  node_ = Harness::make_node("legacy_instant");
  Harness::set_running(*node_, false);
  Harness::reset(*node_);
  EXPECT_EQ(Harness::attitude_n(*node_), 0u);
  EXPECT_TRUE(Harness::reinit_pending(*node_));
  // Mode 0 ignores history buffers; deferred reinit must still clear the flag
  // without depending on pre-enable samples.
  Harness::set_running(*node_, true);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
  while (std::chrono::steady_clock::now() < deadline && Harness::reinit_pending(*node_)) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  EXPECT_FALSE(Harness::reinit_pending(*node_));
  EXPECT_EQ(Harness::attitude_n(*node_), 0u);
}

}  // namespace
