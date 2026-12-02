#include <gtest/gtest.h>

#include "lc_test_a1_drift_inject.hpp"

using localslam::lc_test_a1::Config;
using localslam::lc_test_a1::State;
using localslam::lc_test_a1::inside_trigger;
using localslam::lc_test_a1::should_fire;

TEST(LcTestA1, disabled_never_fires)
{
  Config cfg;
  cfg.enabled = false;
  State st;
  EXPECT_FALSE(should_fire(st, 100.0, 0.0, cfg));
  EXPECT_FALSE(st.fired);
}

TEST(LcTestA1, fires_once_at_corner)
{
  Config cfg;
  cfg.enabled = true;
  cfg.trigger_x = 100.0;
  cfg.trigger_y = 0.0;
  cfg.trigger_radius_m = 8.0;
  cfg.min_travel_x_m = 60.0;
  State st;
  EXPECT_TRUE(inside_trigger(98.0, 1.0, cfg));
  EXPECT_TRUE(should_fire(st, 98.0, 1.0, cfg));
  EXPECT_TRUE(st.fired);
  EXPECT_FALSE(should_fire(st, 98.0, 1.0, cfg));
}

TEST(LcTestA1, too_far_from_home_x)
{
  Config cfg;
  cfg.min_travel_x_m = 80.0;
  EXPECT_FALSE(inside_trigger(50.0, 0.0, cfg));
}