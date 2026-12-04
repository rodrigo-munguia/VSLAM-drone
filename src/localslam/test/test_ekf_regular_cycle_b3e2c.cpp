#include <gtest/gtest.h>
#include <unordered_set>

#include "ekf.hpp"
#include "pending_latest_slots.hpp"
#include "parameters.hpp"
#include "time_diag.hpp"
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
  par.Pred_dt_max = 0.05;
  par.Pred_meas_max_gap_s = 60.0;
  par.Max_freq_output = 50;
  par.Sigma_w = 0.05;
  par.Sigma_a = 0.5;
  par.Sigma_att_update = 0.001;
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

TEST(EkfRegularB3e2c, CycleNotDueBeforeNominalInterval)
{
  parameters par = make_par();
  EKF ekf(par);
  DATA init = att(0);
  ekf.system_init(init);
  ekf.latch_authoritative_state_time_after_init(init);
  const TimestampNs logical{10'000'000LL, true};
  EXPECT_FALSE(ekf.regular_cycle_is_due(logical));
}

TEST(EkfRegularB3e2c, CompletedCycleRequiresPositivePropagation)
{
  parameters par = make_par();
  EKF ekf(par);
  DATA init = att(0);
  ekf.system_init(init);
  ekf.latch_authoritative_state_time_after_init(init);
  const TimestampNs target{20'000'000LL, true};
  ASSERT_TRUE(ekf.regular_cycle_is_due(target));
  const auto r = ekf.propagate_authoritative_state_to_time(target);
  ASSERT_TRUE(r.executed);
  EXPECT_EQ(ekf.state_time().ns, 20'000'000LL);
}

TEST(EkfRegularB3e2c, ExcessiveGapRejectedExplicitly)
{
  parameters par = make_par();
  par.Pred_meas_max_gap_s = 0.5;
  EKF ekf(par);
  DATA init = att(0);
  ekf.system_init(init);
  ekf.latch_authoritative_state_time_after_init(init);
  const TimestampNs far{2'000'000'000LL, true};
  const auto r = ekf.propagate_authoritative_state_to_time(far);
  EXPECT_FALSE(r.executed);
  EXPECT_TRUE(r.skipped_gap_too_large);
  EXPECT_EQ(ekf.state_time().ns, 0);
}

TEST(EkfRegularB3e2c, CycleHelperRejectsOriginalGapWithoutClamping)
{
  parameters par = make_par();
  par.Pred_meas_max_gap_s = 0.5;
  par.Max_freq_output = 10;
  EKF ekf(par);
  DATA init = att(0);
  ekf.system_init(init);
  ekf.latch_authoritative_state_time_after_init(init);
  const TimestampNs far{2'000'000'000LL, true};
  const auto r = ekf.run_cycle_physical_prediction(far);
  EXPECT_FALSE(r.executed);
  EXPECT_TRUE(r.skipped_gap_too_large);
  EXPECT_EQ(ekf.state_time().ns, 0);
}

TEST(EkfRegularB3e2c, MaxAcqNsDefersLaterMeasurement)
{
  localslam::PendingLatestSlots buf;
  localslam::MeasurementSelectionConfig cfg;
  localslam::RangeFrameAssociationState assoc;
  buf.admit(att(50'000'000LL), cfg);
  std::unordered_set<std::string> excluded;
  auto inside = buf.take_oldest_excluding_modalities(
    excluded, assoc, cfg, 30'000'000LL);
  EXPECT_FALSE(inside.available);
  EXPECT_EQ(buf.occupied_slots(), 1u);
}

TEST(EkfRegularB3e2c, ChronologicalMultiModalityWithinCycleWindow)
{
  localslam::PendingLatestSlots buf;
  localslam::MeasurementSelectionConfig cfg;
  localslam::RangeFrameAssociationState assoc;
  buf.admit(alt_at(15'000'000LL), cfg);
  buf.admit(att(10'000'000LL), cfg);
  std::unordered_set<std::string> excluded;
  const int64_t cycle_end = 20'000'000LL;
  auto p1 = buf.take_oldest_excluding_modalities(
    excluded, assoc, cfg, cycle_end);
  ASSERT_TRUE(p1.available);
  EXPECT_EQ(data_acquisition_time(p1.dat).ns, 10'000'000LL);
  excluded.insert(p1.dat.data_type);
  auto p2 = buf.take_oldest_excluding_modalities(
    excluded, assoc, cfg, cycle_end);
  ASSERT_TRUE(p2.available);
  EXPECT_EQ(data_acquisition_time(p2.dat).ns, 15'000'000LL);
}

TEST(EkfRegularB3e2c, EqualTimestampMeasStepWithoutExtraPropagate)
{
  localslam::time_diag::set_enabled_for_test(true);
  parameters par = make_par();
  EKF ekf(par);
  DATA init = att(1'000'000'000LL);
  ekf.system_init(init);
  ekf.latch_authoritative_state_time_after_init(init);
  DATA m = att(1'000'000'000LL);
  const uint64_t equal_before = localslam::time_diag::test_meas_equal_count();
  ekf.ekf_step(m);
  EXPECT_GE(localslam::time_diag::test_meas_equal_count(), equal_before);
  EXPECT_EQ(ekf.state_time().ns, 1'000'000'000LL);
  localslam::time_diag::set_enabled_for_test(false);
}

TEST(EkfRegularB3e2c, StateAgeDiagnosticAggregate)
{
  localslam::time_diag::set_enabled_for_test(true);
  localslam::time_diag::record_state_age_logical_vs_authoritative(
    5'000'000'000LL, 1'000'000'000LL);
  EXPECT_EQ(localslam::time_diag::test_state_age_ns_max(), 4'000'000'000LL);
  localslam::time_diag::set_enabled_for_test(false);
}