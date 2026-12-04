#include <gtest/gtest.h>

#include "time_diag.hpp"

using localslam::time_diag::PredictionObs;
using localslam::time_diag::PredictionRecord;
using localslam::time_diag::observe_prediction_step;
using localslam::time_diag::record_measurement_buffered;
using localslam::time_diag::record_measurement_consumed;
using localslam::time_diag::record_prediction_step;
using localslam::time_diag::reset_counters;
using localslam::time_diag::set_enabled_for_test;
using localslam::time_diag::test_cum_cap_truncated_s;
using localslam::time_diag::write_summary;

TEST(TimeDiag, BelowCapSinglePrediction)
{
  PredictionObs obs;
  obs.elapsed_wall_s = 0.01;
  obs.mono_cam_frame_period_s = 0.033333;
  obs.max_freq_output = 100;
  obs.data_type = "attitude";
  const PredictionRecord rec = observe_prediction_step(obs);
  EXPECT_FALSE(rec.cap_active);
  EXPECT_NEAR(rec.after_cap_s, 0.01, 1e-9);
  EXPECT_TRUE(rec.gate_open);
  EXPECT_TRUE(rec.pred_executed);
}

TEST(TimeDiag, ExceedsCapTruncatesNotRecoveredAsSameInterval)
{
  PredictionObs obs;
  obs.elapsed_wall_s = 0.10;
  obs.mono_cam_frame_period_s = 0.033333;
  obs.max_freq_output = 1;
  obs.data_type = "frame";
  const PredictionRecord rec = observe_prediction_step(obs);
  EXPECT_TRUE(rec.cap_active);
  EXPECT_NEAR(rec.after_cap_s, 0.033333, 1e-4);
  EXPECT_NEAR(rec.requested_wall_s - rec.after_cap_s, 0.10 - 0.033333, 1e-4);
  EXPECT_TRUE(rec.last_time_advanced);
  // Subsequent small elapsed is a NEW interval — not labeled as recovery of truncation.
  obs.elapsed_wall_s = 0.002;
  obs.data_type = "";
  const PredictionRecord rec2 = observe_prediction_step(obs);
  EXPECT_FALSE(rec2.cap_active);
  EXPECT_FALSE(rec2.gate_open);  // throttled: dt < 1/max and empty datatype
}

TEST(TimeDiag, ThrottleDoesNotApplyPrediction)
{
  set_enabled_for_test(true);
  reset_counters();
  PredictionObs obs;
  obs.elapsed_wall_s = 0.001;
  obs.mono_cam_frame_period_s = 0.033333;
  obs.max_freq_output = 33;
  obs.data_type = "";
  PredictionRecord rec = observe_prediction_step(obs);
  EXPECT_FALSE(rec.gate_open);
  record_prediction_step(obs, rec);
  rec = observe_prediction_step(obs);
  EXPECT_FALSE(rec.pred_executed);
  set_enabled_for_test(false);
}

TEST(TimeDiag, OverwriteAndOrderAccounting)
{
  set_enabled_for_test(true);
  reset_counters();
  record_measurement_buffered("attitude", 100, false);
  record_measurement_buffered("attitude", 200, true);
  record_measurement_consumed("attitude", 200, 0, 0, false, 0);
  record_measurement_consumed("frame", 150, 0, 0, true, 150);
  write_summary();
  set_enabled_for_test(false);
}

TEST(TimeDiag, CapTruncationAccounting)
{
  set_enabled_for_test(true);
  reset_counters();
  PredictionObs obs;
  obs.elapsed_wall_s = 0.10;
  obs.mono_cam_frame_period_s = 0.033333;
  obs.max_freq_output = 1;
  obs.data_type = "attitude";
  auto rec = observe_prediction_step(obs);
  record_prediction_step(obs, rec);
  EXPECT_NEAR(test_cum_cap_truncated_s(), 0.10 - 0.033333, 1e-4);
  set_enabled_for_test(false);
}

TEST(TimeDiag, DisabledIsNoOp)
{
  set_enabled_for_test(false);
  reset_counters();
  record_measurement_buffered("frame", 1, false);
  record_prediction_step(PredictionObs{}, PredictionRecord{});
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}