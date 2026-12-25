#include <gtest/gtest.h>

#include "ekf.hpp"
#include "localslam_types.hpp"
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

}  // namespace

TEST(EkfUnifiedB3e1, CatchUpLargerIntervalWhenBehind)
{
  parameters par = make_par();
  EKF ekf(par);
  DATA init = att(0);
  ekf.system_init(init);
  ekf.latch_authoritative_state_time_after_init(init);
  const TimestampNs cap{5'000'000'000LL, true};
  const auto r = ekf.run_cycle_physical_prediction(cap);
  ASSERT_TRUE(r.executed);
  EXPECT_GT(r.applied_dt_s, 0.02);
  EXPECT_LT(r.applied_dt_s, par.Pred_meas_max_gap_s + 1e-6);
}

TEST(EkfUnifiedB3e1, AtLeastOnePredictPerCycleWhenDue)
{
  parameters par = make_par();
  EKF ekf(par);
  DATA init = att(0);
  ekf.system_init(init);
  ekf.latch_authoritative_state_time_after_init(init);
  const TimestampNs cap{50'000'000LL, true};
  const auto r = ekf.run_cycle_physical_prediction(cap);
  ASSERT_TRUE(r.executed);
  EXPECT_GT(r.propagate.integrated_s, 0.0);
}