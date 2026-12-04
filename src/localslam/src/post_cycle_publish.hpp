#pragma once

namespace localslam
{

struct PostCyclePublishPlan
{
  bool regular_state{false};
  bool visual_map{false};
  bool keyframe{false};
  bool keyframe_cl{false};
};

/**
 * Decide what to publish after a completed regular cycle.
 *
 * Regular odometry/path follows Max_freq_output.
 * Visual map/features publish only if Visual_update_e ran this cycle — not
 * because the last correction happened to be a frame. A later attitude
 * (or tail predict) must not suppress that map.
 * Keyframes are independent of both last-type and the odometry throttle so
 * a generated snapshot is not dropped while waiting for the next odom slot.
 */
inline PostCyclePublishPlan plan_post_cycle_publications(
  bool cycle_completed,
  bool regular_state_due,
  bool visual_update_executed,
  bool keyframe_available,
  bool keyframe_cl_available)
{
  PostCyclePublishPlan p;
  if (!cycle_completed) {
    return p;
  }
  p.regular_state = regular_state_due;
  p.visual_map = visual_update_executed;
  p.keyframe = keyframe_available;
  p.keyframe_cl = keyframe_cl_available;
  return p;
}

}  // namespace localslam
