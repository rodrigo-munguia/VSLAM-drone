/**
 * LSLAM-TIME-B3e: logical-time prediction-only execution.
 */

#include <gtest/gtest.h>

#include "ekf.hpp"
#include "localslam_types.hpp"
#include "parameters.hpp"
#include "time_diag.hpp"
#include "timestamp.hpp"

namespace
{

parameters make_par()
{
  parameters par = {};
  par.Robot_state_size = 13;
  par.Attitude_update = true;
  par.Visual_update = false;
  par.Prediction_model = "noise_driven";
  par.Attitude_representation = "euler";
  par.Pred_dt_max = 0.05;
  par.Pred_meas_max_gap_s = 60.0;
  par.Max_freq_output = 10;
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
  d.att.yaw = 0.1f;
  return d;
}

}  // namespace

TEST(EkfPredictionOnlyB3e, NoPredictionBeforeInit)
{
  parameters par = make_par();
  EKF ekf(par);
  const TimestampNs logical{2'000'000'000LL, true};
  const auto r = ekf.run_cycle_physical_prediction(logical);
  EXPECT_FALSE(r.executed);
  EXPECT_TRUE(r.skipped_not_initialized);
}

TEST(EkfPredictionOnlyB3e, AdvancesStateAfterInit)
{
  localslam::time_diag::set_enabled_for_test(true);
  parameters par = make_par();
  EKF ekf(par);
  DATA init = att(1'000'000'000LL);
  ekf.system_init(init);
  ekf.latch_authoritative_state_time_after_init(init);
  const TimestampNs logical{1'105'000'000LL, true};
  const auto r = ekf.run_cycle_physical_prediction(logical);
  EXPECT_TRUE(r.executed);
  EXPECT_EQ(ekf.state_time().ns, 1'105'000'000LL);
  EXPECT_GE(localslam::time_diag::test_meas_b3e_prediction_only_count(), 1u);
  localslam::time_diag::set_enabled_for_test(false);
}

TEST(EkfPredictionOnlyB3e, MinIntervalFromMaxFreqOutput)
{
  parameters par = make_par();
  EKF ekf(par);
  DATA init = att(0);
  ekf.system_init(init);
  ekf.latch_authoritative_state_time_after_init(init);
  const TimestampNs too_soon{50'000'000LL, true};
  const auto r = ekf.run_cycle_physical_prediction(too_soon);
  EXPECT_FALSE(r.executed);
  EXPECT_TRUE(r.skipped_not_due);
  const TimestampNs due{100'000'001LL, true};
  const auto r2 = ekf.run_cycle_physical_prediction(due);
  EXPECT_TRUE(r2.executed);
}

TEST(EkfPredictionOnlyB3e, NoAdvanceWhenLogicalUnchanged)
{
  parameters par = make_par();
  EKF ekf(par);
  DATA init = att(1'000'000'000LL);
  ekf.system_init(init);
  ekf.latch_authoritative_state_time_after_init(init);
  const TimestampNs same{1'000'000'000LL, true};
  const auto r = ekf.run_cycle_physical_prediction(same);
  EXPECT_FALSE(r.executed);
  EXPECT_TRUE(r.skipped_not_due);
}

TEST(EkfPredictionOnlyB3e, FullIntervalPropagation)
{
  parameters par = make_par();
  EKF ekf(par);
  DATA init = att(0);
  ekf.system_init(init);
  ekf.latch_authoritative_state_time_after_init(init);
  for (int i = 0; i < 5; ++i) {
    const int64_t cap_ns = static_cast<int64_t>(i + 1) * 100'000'000LL;
    const auto r =
      ekf.run_cycle_physical_prediction(TimestampNs{cap_ns, true});
    ASSERT_TRUE(r.executed);
    EXPECT_NEAR(r.applied_dt_s, 0.1, 1e-5);
    EXPECT_EQ(ekf.state_time().ns, cap_ns);
  }
}

TEST(EkfPredictionOnlyB3e, MultipleNominalStepsBetweenMeasurements)
{
  parameters par = make_par();
  EKF ekf(par);
  DATA init = att(0);
  ekf.system_init(init);
  ekf.latch_authoritative_state_time_after_init(init);
  ASSERT_TRUE(
    ekf.run_cycle_physical_prediction(TimestampNs{100'000'000LL, true})
      .executed);
  ASSERT_TRUE(
    ekf.run_cycle_physical_prediction(TimestampNs{200'000'000LL, true})
      .executed);
  EXPECT_EQ(ekf.state_time().ns, 200'000'000LL);
  DATA m = att(300'000'000LL);
  ekf.ekf_step(m);
  EXPECT_EQ(ekf.state_time().ns, 300'000'000LL);
}

TEST(EkfPredictionOnlyB3e, PredictionThenMeasurementCorrection)
{
  parameters par = make_par();
  EKF ekf(par);
  DATA init = att(0);
  ekf.system_init(init);
  ekf.latch_authoritative_state_time_after_init(init);
  EXPECT_TRUE(
    ekf.run_cycle_physical_prediction(TimestampNs{100'000'000LL, true}).executed);
  DATA m = att(250'000'000LL);
  ekf.ekf_step(m);
  EXPECT_EQ(ekf.state_time().ns, 250'000'000LL);
}

TEST(EkfPredictionOnlyB3e, BackwardLogicalClockRejected)
{
  parameters par = make_par();
  EKF ekf(par);
  DATA init = att(1'000'000'000LL);
  ekf.system_init(init);
  ekf.latch_authoritative_state_time_after_init(init);
  const TimestampNs back{500'000'000LL, true};
  const auto r = ekf.run_cycle_physical_prediction(back);
  EXPECT_FALSE(r.executed);
  EXPECT_TRUE(r.skipped_backward_clock);
}

TEST(EkfPredictionOnlyB3e, IdenticalLogicalSequenceDifferentWaits)
{
  auto run_sequence = []() {
    parameters par = make_par();
    EKF ekf(par);
    DATA init = att(0);
    ekf.system_init(init);
    ekf.latch_authoritative_state_time_after_init(init);
  std::vector<int64_t> logical{100'000'000LL, 200'000'000LL, 350'000'000LL};
    std::vector<int64_t> state_trace;
    for (int64_t ns : logical) {
      (void)ekf.run_cycle_physical_prediction(TimestampNs{ns, true});
      state_trace.push_back(ekf.state_time().ns);
    }
    return state_trace;
  };
  EXPECT_EQ(run_sequence(), run_sequence());
}