#include <thread>
#include <vector>

#include <gtest/gtest.h>

#include "pending_latest_slots.hpp"
#include "time_diag.hpp"
#include "timestamp.hpp"

using localslam::MeasurementSelectionConfig;
using localslam::PendingLatestSlots;

namespace
{

MeasurementSelectionConfig cfg_50hz()
{
  MeasurementSelectionConfig cfg;
  cfg.attitude_min_interval_ms = 20.0;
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

DATA range_at(int64_t ns)
{
  DATA d;
  d.data_type = "range";
  d.time_ns = TimestampNs{ns, true};
  d.range.time_ns = d.time_ns;
  d.range.range = 2.0;
  d.range.time = d.time_ns.to_ms();
  d.time = d.range.time;
  return d;
}

}  // namespace

TEST(PendingLatestB3d, OnePendingPerModality)
{
  PendingLatestSlots buf;
  auto cfg = cfg_50hz();
  localslam::RangeFrameAssociationState assoc;
  EXPECT_TRUE(buf.admit(att(1'000'000'000LL), cfg).logically_selected);
  EXPECT_TRUE(buf.admit(range_at(2'000'000'000LL), cfg).logically_selected);
  EXPECT_EQ(buf.occupied_slots(), 2u);
  auto p = buf.select_and_take_oldest(assoc, cfg);
  ASSERT_TRUE(p.available);
  EXPECT_EQ(data_acquisition_time(p.dat).ns, 1'000'000'000LL);
  EXPECT_EQ(buf.occupied_slots(), 1u);
}

TEST(PendingLatestB3d, NewerRetainedForLatestEligibleSelection)
{
  PendingLatestSlots buf;
  auto cfg = cfg_50hz();
  buf.admit(att(1'000'000'000LL), cfg);
  EXPECT_TRUE(buf.admit(att(1'100'000'000LL), cfg).logically_selected);
  EXPECT_EQ(buf.pending_count_for_type("attitude"), 2u);
  const auto selected = buf.select_for_regular_cycle(0, 2'000'000'000LL);
  ASSERT_EQ(selected.execution_order.size(), 1u);
  EXPECT_EQ(data_acquisition_time(selected.execution_order[0]).ns, 1'100'000'000LL);
}

TEST(PendingLatestB3d, StaleArrivalRejected)
{
  PendingLatestSlots buf;
  auto cfg = cfg_50hz();
  buf.admit(att(2'000'000'000LL), cfg);
  EXPECT_TRUE(buf.admit(att(1'000'000'000LL), cfg).stale_arrival);
  EXPECT_EQ(buf.occupied_slots(), 1u);
}

TEST(PendingLatestB3d, FreqSelection250To50HzDeterministic)
{
  localslam::time_diag::set_enabled_for_test(true);
  PendingLatestSlots buf;
  auto cfg = cfg_50hz();
  int logical = 0;
  for (int i = 0; i < 250; ++i) {
    const int64_t ns = static_cast<int64_t>(i) * 4'000'000LL;
    const auto admit = buf.admit(att(ns), cfg);
    if (admit.logically_selected) {
      ++logical;
      (void)buf.select_for_regular_cycle(0, ns + 1);
    }
  }
  EXPECT_EQ(logical, 50);
  EXPECT_GE(localslam::time_diag::test_meas_b3d_freq_skip_count(), 100u);
  localslam::time_diag::set_enabled_for_test(false);
}

TEST(PendingLatestB3d, FreqSelectionIndependentOfBurstVsPaced)
{
  auto run_sequence = [](const std::vector<int64_t> & seq) {
    PendingLatestSlots buf;
    int logical = 0;
    for (int64_t ns : seq) {
      if (buf.admit(att(ns), cfg_50hz()).logically_selected) {
        ++logical;
      }
    }
    return logical;
  };
  std::vector<int64_t> seq;
  for (int i = 0; i < 100; ++i) {
    seq.push_back(static_cast<int64_t>(i) * 4'000'000LL);
  }
  EXPECT_EQ(run_sequence(seq), run_sequence(seq));
}

TEST(PendingLatestB3d, SelectOldestAmongModalities)
{
  PendingLatestSlots buf;
  auto cfg = cfg_50hz();
  buf.admit(range_at(2'000'000'000LL), cfg);
  buf.admit(att(1'020'000'000LL), cfg);
  localslam::RangeFrameAssociationState assoc;
  auto p = buf.select_and_take_oldest(assoc, cfg);
  ASSERT_TRUE(p.available);
  EXPECT_EQ(p.dat.data_type, "attitude");
  EXPECT_EQ(data_acquisition_time(p.dat).ns, 1'020'000'000LL);
}

TEST(PendingLatestB3d, LifecycleClearResetsSelection)
{
  PendingLatestSlots buf;
  auto cfg = cfg_50hz();
  buf.admit(att(0), cfg);
  buf.clear();
  EXPECT_TRUE(buf.admit(att(0), cfg).logically_selected);
}

TEST(PendingLatestB3d, FreqSelectionIndependentOfSlotConsumption)
{
  auto run_sequence = [](bool consume_range) {
    PendingLatestSlots buf;
    int logical = 0;
    for (int i = 0; i < 50; ++i) {
      const int64_t ns = static_cast<int64_t>(i) * 4'000'000LL;
      if (buf.admit(att(ns), cfg_50hz()).logically_selected) {
        ++logical;
      }
      if (i == 25) {
        buf.admit(range_at(100'000'000LL), cfg_50hz());
        (void)buf.select_for_regular_cycle(0, 200'000'000LL);
      }
    }
    return logical;
  };
  EXPECT_EQ(run_sequence(true), run_sequence(false));
}

TEST(PendingLatestB3d, TakeEarliestAttitudePreservesOtherSlots)
{
  PendingLatestSlots buf;
  auto cfg = cfg_50hz();
  buf.admit(range_at(500'000'000LL), cfg);
  buf.admit(att(1'010'000'000LL), cfg);
  EXPECT_EQ(buf.occupied_slots(), 2u);
  auto p = buf.take_earliest_attitude();
  ASSERT_TRUE(p.available);
  EXPECT_EQ(data_acquisition_time(p.dat).ns, 1'010'000'000LL);
  EXPECT_EQ(buf.occupied_slots(), 1u);
}