// VMT-IMPL-A7a pending-image sync tests I–O (partial).

#include "ros/pending_image_queue.hpp"
#include "camera_extrinsics.hpp"
#include "camera_pose_query.hpp"
#include "nav_types.hpp"
#include "quat_math.hpp"

#include <gtest/gtest.h>
#include <opencv2/core.hpp>

#include <optional>
#include <vector>

namespace
{

using vmt::CameraExtrinsics;
using vmt::CameraPose;
using vmt::CameraPoseQuery;
using vmt::NavBufferConfig;
using vmt::PendingDropReason;
using vmt::PendingImage;
using vmt::PendingImageQueue;
using vmt::PendingImageQueueConfig;
using vmt::PendingProcessOutcome;
using vmt::Timestamp;
using vmt::TimestampedAttitude;
using vmt::TimestampedPosition;
using vmt::Vec3d;
using vmt::quat_identity;

cv::Mat tiny_gray()
{
  return cv::Mat(8, 8, CV_8UC1, cv::Scalar(128));
}

CameraExtrinsics identity_ext()
{
  CameraExtrinsics e;
  e.p_BC = Vec3d(0, 0, 0);
  e.q_BC = quat_identity();
  return e;
}

void insert_nav(CameraPoseQuery & q, Timestamp t, const Vec3d & p)
{
  TimestampedPosition pos;
  pos.stamp = t;
  pos.p_M = p;
  TimestampedAttitude att;
  att.stamp = t;
  att.q_MB = quat_identity();
  q.navigation().insert_position(pos);
  q.navigation().insert_attitude(att);
}

}  // namespace

TEST(VmtRosSync, ImageBeforeNavigationWaitsThenProcesses)
{
  PendingImageQueueConfig cfg;
  cfg.max_pending = 8;
  cfg.max_wait_ns = 1'000'000'000LL;
  PendingImageQueue queue(cfg);
  CameraPoseQuery pose(NavBufferConfig{}, identity_ext());

  PendingDropReason drop = PendingDropReason::None;
  ASSERT_TRUE(queue.enqueue(100, tiny_gray(), &drop));

  int processed = 0;
  queue.drain(
    pose, true, true, true, std::nullopt,
    [&](const PendingImage &, const CameraPose &) {
      PendingProcessOutcome o;
      o.processed = true;
      ++processed;
      return o;
    });
  EXPECT_EQ(processed, 0);
  EXPECT_EQ(queue.size(), 1u);

  insert_nav(pose, 50, Vec3d(0, 0, 0));
  insert_nav(pose, 150, Vec3d(1, 0, 0));

  queue.drain(
    pose, true, true, true, pose.navigation().positions().newest_stamp(),
    [&](const PendingImage & p, const CameraPose & cam) {
      EXPECT_EQ(p.stamp, 100);
      EXPECT_EQ(cam.stamp, 100);
      PendingProcessOutcome o;
      o.processed = true;
      ++processed;
      return o;
    });
  EXPECT_EQ(processed, 1);
  EXPECT_EQ(queue.size(), 0u);
}

TEST(VmtRosSync, ChronologicalProcessingIndependentRates)
{
  PendingImageQueueConfig cfg;
  cfg.max_wait_ns = 5'000'000'000LL;
  PendingImageQueue queue(cfg);
  CameraPoseQuery pose(NavBufferConfig{}, identity_ext());

  // Attitude-like denser stamps vs position — both available at image times.
  for (Timestamp t = 0; t <= 300; t += 50) {
    insert_nav(pose, t, Vec3d(static_cast<double>(t) * 0.01, 0, 1));
  }

  PendingDropReason drop = PendingDropReason::None;
  ASSERT_TRUE(queue.enqueue(200, tiny_gray(), &drop));
  ASSERT_TRUE(queue.enqueue(100, tiny_gray(), &drop));  // OOO arrival
  ASSERT_TRUE(queue.enqueue(150, tiny_gray(), &drop));

  std::vector<Timestamp> order;
  queue.drain(
    pose, true, true, true, pose.navigation().positions().newest_stamp(),
    [&](const PendingImage & p, const CameraPose &) {
      order.push_back(p.stamp);
      PendingProcessOutcome o;
      o.processed = true;
      return o;
    });
  ASSERT_EQ(order.size(), 3u);
  EXPECT_EQ(order[0], 100);
  EXPECT_EQ(order[1], 150);
  EXPECT_EQ(order[2], 200);
}

TEST(VmtRosSync, DuplicateAndOverflowAndTimeout)
{
  PendingImageQueueConfig cfg;
  cfg.max_pending = 2;
  cfg.max_wait_ns = 100;
  PendingImageQueue queue(cfg);
  CameraPoseQuery pose(NavBufferConfig{}, identity_ext());

  PendingDropReason drop = PendingDropReason::None;
  ASSERT_TRUE(queue.enqueue(10, tiny_gray(), &drop));
  EXPECT_FALSE(queue.enqueue(10, tiny_gray(), &drop));
  EXPECT_EQ(drop, PendingDropReason::DuplicateStamp);

  ASSERT_TRUE(queue.enqueue(20, tiny_gray(), &drop));
  ASSERT_TRUE(queue.enqueue(30, tiny_gray(), &drop));  // overflow drops 10
  EXPECT_GE(queue.diagnostics().dropped_overflow, 1u);
  EXPECT_EQ(queue.size(), 2u);

  // Newest nav far past head without brackets → timeout.
  insert_nav(pose, 1000, Vec3d(0, 0, 0));
  insert_nav(pose, 1100, Vec3d(0, 0, 0));
  // Head stamps 20/30 have no bracket around them if only 1000/1100 exist.
  queue.drain(
    pose, true, true, true, pose.navigation().positions().newest_stamp(),
    [&](const PendingImage &, const CameraPose &) {
      PendingProcessOutcome o;
      o.processed = true;
      return o;
    });
  EXPECT_GE(queue.diagnostics().dropped_timeout, 1u);
}

TEST(VmtRosSync, NewerFrameDoesNotSkipOlderEligible)
{
  PendingImageQueueConfig cfg;
  cfg.max_wait_ns = 1'000'000'000LL;
  PendingImageQueue queue(cfg);
  CameraPoseQuery pose(NavBufferConfig{}, identity_ext());

  PendingDropReason drop = PendingDropReason::None;
  ASSERT_TRUE(queue.enqueue(100, tiny_gray(), &drop));
  ASSERT_TRUE(queue.enqueue(200, tiny_gray(), &drop));

  // Only nav around 200 — older still waiting; must not process 200 first.
  insert_nav(pose, 180, Vec3d(0, 0, 0));
  insert_nav(pose, 220, Vec3d(0, 0, 0));

  std::vector<Timestamp> order;
  queue.drain(
    pose, true, true, true, pose.navigation().positions().newest_stamp(),
    [&](const PendingImage & p, const CameraPose &) {
      order.push_back(p.stamp);
      PendingProcessOutcome o;
      o.processed = true;
      return o;
    });
  EXPECT_TRUE(order.empty());
  EXPECT_EQ(queue.size(), 2u);

  insert_nav(pose, 80, Vec3d(0, 0, 0));
  insert_nav(pose, 120, Vec3d(0, 0, 0));
  queue.drain(
    pose, true, true, true, pose.navigation().positions().newest_stamp(),
    [&](const PendingImage & p, const CameraPose &) {
      order.push_back(p.stamp);
      PendingProcessOutcome o;
      o.processed = true;
      return o;
    });
  ASSERT_EQ(order.size(), 2u);
  EXPECT_EQ(order[0], 100);
  EXPECT_EQ(order[1], 200);
}

TEST(VmtRosSync, ClockResetClearsQueue)
{
  PendingImageQueue queue;
  PendingDropReason drop = PendingDropReason::None;
  ASSERT_TRUE(queue.enqueue(1, tiny_gray(), &drop));
  ASSERT_TRUE(queue.enqueue(2, tiny_gray(), &drop));
  queue.clear(PendingDropReason::ClockReset);
  EXPECT_EQ(queue.size(), 0u);
  EXPECT_EQ(queue.diagnostics().dropped_clock_reset, 2u);
}

TEST(VmtRosSync, MissingCalibrationHoldsThenTimesOut)
{
  PendingImageQueueConfig cfg;
  cfg.max_wait_ns = 50;
  PendingImageQueue queue(cfg);
  CameraPoseQuery pose(NavBufferConfig{}, identity_ext());
  insert_nav(pose, 0, Vec3d(0, 0, 0));
  insert_nav(pose, 200, Vec3d(0, 0, 0));

  PendingDropReason drop = PendingDropReason::None;
  ASSERT_TRUE(queue.enqueue(100, tiny_gray(), &drop));
  queue.drain(
    pose, true, false, true, pose.navigation().positions().newest_stamp(),
    [&](const PendingImage &, const CameraPose &) {
      PendingProcessOutcome o;
      o.processed = true;
      return o;
    });
  EXPECT_GE(queue.diagnostics().dropped_missing_calibration, 1u);
}
