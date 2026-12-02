#ifndef LOCALSLAM_LC_TEST_A1_DRIFT_INJECT_HPP_
#define LOCALSLAM_LC_TEST_A1_DRIFT_INJECT_HPP_

/**
 * GSLAM-LC-TEST-A1: one-shot coherent LocalSLAM nav XY shift at a mission corner.
 * Disabled by default. Does not modify Global map or invoke CL/BA position apply.
 */

#include <cmath>

namespace localslam::lc_test_a1
{

struct Config
{
  bool enabled{false};
  double dx{4.0};
  double dy{0.0};
  double trigger_x{100.0};
  double trigger_y{0.0};
  double trigger_radius_m{8.0};
  double min_travel_x_m{60.0};
};

struct State
{
  bool fired{false};
  double observed_x{0.0};
  double observed_y{0.0};
};

inline bool inside_trigger(
  double cam_x, double cam_y, const Config & cfg)
{
  const double d = std::hypot(cam_x - cfg.trigger_x, cam_y - cfg.trigger_y);
  return d <= cfg.trigger_radius_m && cam_x >= cfg.min_travel_x_m;
}

/** Returns true exactly once when the trigger region is entered. */
inline bool should_fire(State & st, double cam_x, double cam_y, const Config & cfg)
{
  if (!cfg.enabled || st.fired) {
    return false;
  }
  if (!inside_trigger(cam_x, cam_y, cfg)) {
    return false;
  }
  st.fired = true;
  st.observed_x = cam_x;
  st.observed_y = cam_y;
  return true;
}

}  // namespace localslam::lc_test_a1

#endif