#include <cmath>
#include <vector>

#include <gtest/gtest.h>

#include "pending_latest_slots.hpp"
#include "time_diag.hpp"
#include "timestamp.hpp"

using localslam::MeasurementSelectionConfig;
using localslam::PendingLatestSlots;
using localslam::estimation_horizon;
using localslam::measurement_retention_capacity;

namespace
{

MeasurementSelectionConfig cfg_att_33ms()
{
  MeasurementSelectionConfig cfg;
  cfg.attitude_min_interval_ms = 33.333;
  return cfg;
}

DATA att(int64_t ns)
{
  DATA d;
  d.data_type = "attitude";
  d.time_ns = TimestampNs{ns, true};
  d.att.time_ns = d.time_ns;
  d.att.time = d.time_ns.to_ms();
  d.time = d.att.time;
  return d;
}

DATA frame_at(int64_t ns)
{
  DATA d;
  d.data_type = "frame";
  d.time_ns = TimestampNs{ns, true};
  d.frame.time_ns = d.time_ns;
  d.frame.time = d.time_ns.to_ms();
  d.time = d.frame.time;
  return d;
}

DATA range_at(int64_t ns)
{
  DATA d;
  d.data_type = "range";
  d.time_ns = TimestampNs{ns, true};
  d.range.time_ns = d.time_ns;
  d.range.range = 2.0f;
  d.range.time = d.time_ns.to_ms();
  d.time = d.range.time;
  return d;
}

}  // namespace

TEST(TimeE2Horizon, ZeroDelayHorizonEqualsLogical)
{
  const TimestampNs logical{125'000'000LL, true};
  const TimestampNs h = estimation_horizon(logical, 0.0);
  ASSERT_TRUE(h.valid);
  EXPECT_EQ(h.ns, logical.ns);
}

TEST(TimeE2Horizon, DelayedHorizonSubtraction)
{
  const TimestampNs logical{200'000'000LL, true};
  const TimestampNs h = estimation_horizon(logical, 0.125);
  const TimestampNs h0 = estimation_horizon(logical, -1.0);
  EXPECT_EQ(h0.ns, logical.ns);
  ASSERT_TRUE(h.valid);
  EXPECT_EQ(h.ns, 75'000'000LL);
}

TEST(TimeE2Retention, OverflowRejectsIncomingFurthestFuture)
{
  PendingLatestSlots buf;
  MeasurementSelectionConfig cfg;
  cfg.attitude_min_interval_ms = 0.0;
  const int64_t base = 100'000'000LL;
  const int64_t step = 20'000'000LL;
  for (int i = 0; i < 4; ++i) {
    ASSERT_TRUE(buf.admit(range_at(base + i * step), cfg).logically_selected);
  }
  const auto result = buf.admit(range_at(base + 4 * step), cfg);
  EXPECT_FALSE(result.logically_selected);
  EXPECT_TRUE(result.overflow_drop_incoming);
  EXPECT_EQ(buf.pending_count_for_type("range"), 4u);
}

TEST(TimeE2Retention, LatestEligibleDiscardsOlderInWindow)
{
  PendingLatestSlots buf;
  MeasurementSelectionConfig cfg;
  cfg.attitude_min_interval_ms = 0.0;
  const int64_t ms = 1'000'000LL;
  buf.admit(att(120 * ms), cfg);
  buf.admit(att(140 * ms), cfg);
  buf.admit(att(180 * ms), cfg);
  buf.admit(att(220 * ms), cfg);
  const auto selected = buf.select_for_regular_cycle(100 * ms, 200 * ms);
  ASSERT_EQ(selected.execution_order.size(), 1u);
  EXPECT_EQ(data_acquisition_time(selected.execution_order[0]).ns, 180 * ms);
  EXPECT_EQ(buf.pending_count_for_type("attitude"), 1u);
  const auto none = buf.select_for_regular_cycle(0, 150 * ms);
  EXPECT_TRUE(none.execution_order.empty());
  EXPECT_EQ(buf.pending_count_for_type("attitude"), 1u);
}

TEST(TimeE2Retention, Attitude250HzAdmissionApprox28Hz)
{
  PendingLatestSlots buf;
  auto cfg = cfg_att_33ms();
  int admitted = 0;
  const int64_t period_ns = 4'000'000LL;
  for (int i = 0; i < 250; ++i) {
    const int64_t ns = static_cast<int64_t>(i) * period_ns;
    if (buf.admit(att(ns), cfg).logically_selected) {
      ++admitted;
    }
    if (i > 0 && (i % 8) == 7) {
      (void)buf.select_for_regular_cycle(0, ns + 1);
    }
  }
  EXPECT_GE(admitted, 27);
  EXPECT_LE(admitted, 29);
}

TEST(TimeE2Retention, CapacitiesFixed)
{
  EXPECT_EQ(measurement_retention_capacity("attitude"), 8u);
  EXPECT_EQ(measurement_retention_capacity("frame"), 4u);
  EXPECT_EQ(measurement_retention_capacity("range"), 4u);
  EXPECT_EQ(measurement_retention_capacity("alt"), 4u);
  EXPECT_EQ(measurement_retention_capacity("gps"), 1u);
}

TEST(TimeE2Retention, InitWaitsForHorizon)
{
  PendingLatestSlots buf;
  auto cfg = cfg_att_33ms();
  buf.admit(att(200'000'000LL), cfg);
  auto early = buf.take_earliest_attitude_not_after(100'000'000LL);
  EXPECT_FALSE(early.available);
  auto ok = buf.take_earliest_attitude_not_after(200'000'000LL);
  ASSERT_TRUE(ok.available);
  EXPECT_EQ(data_acquisition_time(ok.dat).ns, 200'000'000LL);
}

TEST(TimeE2Retention, ResetClearsBuffers)
{
  PendingLatestSlots buf;
  auto cfg = cfg_att_33ms();
  buf.admit(att(0), cfg);
  buf.clear();
  EXPECT_EQ(buf.occupied_slots(), 0u);
  EXPECT_TRUE(buf.admit(att(0), cfg).logically_selected);
}

TEST(TimeE2Retention, ChronologicalEqualTimestampTieBreak)
{
  PendingLatestSlots buf;
  MeasurementSelectionConfig cfg;
  const int64_t t = 50'000'000LL;
  buf.admit(att(t), cfg);
  buf.admit(range_at(t), cfg);
  const auto selected = buf.select_for_regular_cycle(0, t);
  ASSERT_EQ(selected.execution_order.size(), 2u);
  EXPECT_EQ(selected.execution_order[0].data_type, "attitude");
  EXPECT_EQ(selected.execution_order[1].data_type, "range");
}

TEST(TimeE2Retention, ObsoletePurgeOnCommittedBoundary)
{
  PendingLatestSlots buf;
  MeasurementSelectionConfig cfg;
  cfg.attitude_min_interval_ms = 0.0;
  buf.admit(att(10'000'000LL), cfg);
  buf.admit(att(20'000'000LL), cfg);
  buf.set_committed_state_boundary_ns(15'000'000LL);
  EXPECT_TRUE(buf.admit(att(30'000'000LL), cfg).logically_selected);
  EXPECT_EQ(buf.pending_count_for_type("attitude"), 2u);
  EXPECT_EQ(buf.min_occupied_acquisition_ns(), 20'000'000LL);
}

TEST(TimeE2Diagnostics, OverflowAndUnselectedCounts)
{
  localslam::time_diag::set_enabled_for_test(true);
  PendingLatestSlots buf;
  MeasurementSelectionConfig cfg;
  const int64_t base = 0;
  for (int i = 0; i < 4; ++i) {
    buf.admit(range_at(base + i * 10'000'000LL), cfg);
  }
  (void)buf.admit(range_at(base + 40'000'000LL), cfg);
  (void)buf.select_for_regular_cycle(0, 25'000'000LL);
  EXPECT_GE(localslam::time_diag::test_meas_b3_overflow_future_count(), 1u);
  EXPECT_GE(localslam::time_diag::test_meas_b3_unselected_eligible_drop_count(), 1u);
  localslam::time_diag::set_enabled_for_test(false);
}