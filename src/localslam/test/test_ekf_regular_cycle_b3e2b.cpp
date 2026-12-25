#include <gtest/gtest.h>
#include <unordered_set>

#include "ekf.hpp"
#include "pending_latest_slots.hpp"
#include "parameters.hpp"
#include "timestamp.hpp"

namespace
{

parameters make_par()
{
  parameters par{};
  par.Robot_state_size = 13;
  par.Attitude_update = true;
  par.Visual_update = false;
  par.Prediction_model = "noise_driven";
  par.Attitude_representation = "euler";
  par.Pred_dt_max = 0.05;
  par.Pred_meas_max_gap_s = 60.0;
  par.Max_freq_output = 50;
  par.Sigma_w = 0.05;
  par.Sigma_a = 0.5;
  par.Sigma_att_update = 0.001;
  par.Sigma_att_yaw_update = par.Sigma_att_update;
  par.Tau_r = 0.5;
  par.Tau_p = 1.0e12;
  par.Mono_cam_cc_u = 320.0;
  par.Mono_cam_cc_v = 240.0;
  par.Mono_cam_fc_u = 500.0;
  par.Mono_cam_fc_v = 500.0;
  return par;
}

DATA att(int64_t ns)
{
  DATA d;
  d.data_type = "attitude";
  d.time_ns = TimestampNs{ns, true};
  d.att.time_ns = d.time_ns;
  d.att.roll = 0.0f;
  d.att.pitch = 0.0f;
  d.att.yaw = 0.0f;
  return d;
}

DATA alt_at(int64_t ns)
{
  DATA d;
  d.data_type = "alt";
  d.time_ns = TimestampNs{ns, true};
  d.alt.time_ns = d.time_ns;
  d.alt.altitude = 1.0f;
  return d;
}

}  // namespace

TEST(EkfRegularB3e2b, MultipleConsecutivePredictionsWithoutMeasurements)
{
  parameters par = make_par();
  EKF ekf(par);
  DATA init = att(0);
  ekf.system_init(init);
  ekf.latch_authoritative_state_time_after_init(init);

  int predictions = 0;
  for (int i = 1; i <= 5; ++i) {
    const TimestampNs cap{static_cast<int64_t>(i) * 20'000'000LL, true};
    const auto r = ekf.run_cycle_physical_prediction(cap);
    if (r.executed) {
      ++predictions;
      EXPECT_NEAR(r.applied_dt_s, 0.02, 1e-6);
    }
  }
  EXPECT_EQ(predictions, 5);
  EXPECT_EQ(ekf.state_time().ns, 100'000'000LL);
}

TEST(EkfRegularB3e2b, NoPredictionWhenLogicalTimeUnchanged)
{
  parameters par = make_par();
  EKF ekf(par);
  DATA init = att(0);
  ekf.system_init(init);
  ekf.latch_authoritative_state_time_after_init(init);
  const TimestampNs cap{0, true};
  const auto r = ekf.run_cycle_physical_prediction(cap);
  EXPECT_FALSE(r.executed);
  EXPECT_TRUE(r.skipped_not_due);
}

TEST(EkfRegularB3e2b, FullElapsedIntervalWhenBehindNoCatchUpMultiplier)
{
  parameters par = make_par();
  EKF ekf(par);
  DATA init = att(0);
  ekf.system_init(init);
  ekf.latch_authoritative_state_time_after_init(init);
  const TimestampNs cap{3'000'000'000LL, true};
  const auto r = ekf.run_cycle_physical_prediction(cap);
  ASSERT_TRUE(r.executed);
  EXPECT_NEAR(r.applied_dt_s, 3.0, 1e-6);
  EXPECT_EQ(ekf.state_time().ns, 3'000'000'000LL);
}

TEST(EkfRegularB3e2b, BoundedCorrectionAtMostOnePerModality)
{
  localslam::PendingLatestSlots buf;
  localslam::MeasurementSelectionConfig cfg;
  cfg.attitude_min_interval_ms = 0.0;
  localslam::RangeFrameAssociationState assoc;
  buf.admit(att(2'000'000'000LL), cfg);
  buf.admit(alt_at(1'500'000'000LL), cfg);

  std::unordered_set<std::string> excluded;
  auto p1 = buf.take_oldest_excluding_modalities(excluded, assoc, cfg);
  ASSERT_TRUE(p1.available);
  EXPECT_EQ(p1.dat.data_type, "alt");
  excluded.insert("alt");
  auto p2 = buf.take_oldest_excluding_modalities(excluded, assoc, cfg);
  ASSERT_TRUE(p2.available);
  EXPECT_EQ(p2.dat.data_type, "attitude");
  excluded.insert("attitude");
  auto p3 = buf.take_oldest_excluding_modalities(excluded, assoc, cfg);
  EXPECT_FALSE(p3.available);
  EXPECT_EQ(buf.occupied_slots(), 0u);
}

TEST(EkfRegularB3e2b, TwoModalitiesSameCycleChronological)
{
  localslam::PendingLatestSlots buf;
  localslam::MeasurementSelectionConfig cfg;
  localslam::RangeFrameAssociationState assoc;
  buf.admit(alt_at(2'000'000'000LL), cfg);
  buf.admit(att(1'000'000'000LL), cfg);

  std::unordered_set<std::string> excluded;
  auto p1 = buf.take_oldest_excluding_modalities(excluded, assoc, cfg);
  ASSERT_TRUE(p1.available);
  EXPECT_EQ(data_acquisition_time(p1.dat).ns, 1'000'000'000LL);
  excluded.insert(p1.dat.data_type);
  auto p2 = buf.take_oldest_excluding_modalities(excluded, assoc, cfg);
  ASSERT_TRUE(p2.available);
  EXPECT_EQ(data_acquisition_time(p2.dat).ns, 2'000'000'000LL);
}