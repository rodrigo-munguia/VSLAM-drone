#include "ekf.hpp"
#include "localslam_types.hpp"
#include "parameters.hpp"

#include <gtest/gtest.h>

namespace {

parameters make_par()
{
  parameters par{};
  par.Robot_state_size = 13;
  par.Attitude_update = true;
  par.Altitude_update = false;
  par.Speed_update = false;
  par.Visual_update = false;
  par.GPS_update = false;
  par.Rangetobase_update = false;
  par.CL_Compute_Cp_from_start = false;
  par.Prediction_model = "noise_driven";
  par.Attitude_representation = "euler";
  par.Pred_dt_max = 0.05;
  par.Pred_meas_max_gap_s = 60.0;
  par.Max_freq_output = 100;
  par.Mono_cam_frame_period = 0.0333;
  par.Data_origin = "test";
  par.Robot_init_x = 0.0;
  par.Robot_init_y = 0.0;
  par.Robot_init_z = 0.0;
  par.Robot_init_roll = 0.0;
  par.Robot_init_pitch = 0.0;
  par.Robot_init_yaw = 0.0;
  return par;
}

DATA make_attitude_init_dat(int64_t t_ns, double yaw = 0.1)
{
  DATA dat;
  dat.data_type = "attitude";
  dat.att.roll = 0.01f;
  dat.att.pitch = 0.02f;
  dat.att.yaw = static_cast<float>(yaw);
  dat.att.time_ns.ns = t_ns;
  dat.att.time_ns.valid = true;
  dat.time_ns = dat.att.time_ns;
  return dat;
}

}  // namespace

TEST(InitializationEpochA5d, LatchT0NsAtInit)
{
  parameters par = make_par();
  EKF ekf(par);
  ekf.set_ekf_initialized_statet(false);
  auto dat = make_attitude_init_dat(48'128'000'000LL);
  ekf.system_init(dat);
  ASSERT_TRUE(ekf.get_ekf_initialized_state());
  ekf.latch_authoritative_state_time_after_init(dat);
  EXPECT_EQ(ekf.initialization_epoch_t0_ns(), 48'128'000'000LL);
}

TEST(InitializationEpochA5d, ResetClearsT0UntilRelatch)
{
  parameters par = make_par();
  EKF ekf(par);
  auto dat = make_attitude_init_dat(10'000'000'000LL);
  ekf.system_init(dat);
  ekf.latch_authoritative_state_time_after_init(dat);
  ASSERT_EQ(ekf.initialization_epoch_t0_ns(), 10'000'000'000LL);

  ekf.set_ekf_initialized_statet(false);
  auto dat2 = make_attitude_init_dat(20'000'000'000LL);
  ekf.system_init(dat2);
  ekf.latch_authoritative_state_time_after_init(dat2);
  EXPECT_EQ(ekf.initialization_epoch_t0_ns(), 20'000'000'000LL);
}

TEST(InitializationEpochA5d, C1InitUsesAttitudeAcquisitionTime)
{
  parameters par = make_par();
  EKF ekf(par);
  auto dat = make_attitude_init_dat(47'512'000'000LL, -1.14);
  ekf.system_init_c1_orientation(dat, -0.003, 0.001, -1.147);
  ekf.latch_authoritative_state_time_after_init(dat);
  EXPECT_EQ(ekf.initialization_epoch_t0_ns(), 47'512'000'000LL);
}

TEST(InitializationEpochA5d, Mode2ExternalT0MatchesInitEpoch)
{
  parameters par = make_par();
  EKF ekf(par);
  auto dat = make_attitude_init_dat(48'128'000'000LL);
  ekf.system_init_c1_orientation(dat, 0.0, 0.0, -1.14);
  ekf.latch_authoritative_state_time_after_init(dat);
  const int64_t t0 = ekf.initialization_epoch_t0_ns();
  ekf.begin_external_xy_aiding(t0, t0 + static_cast<int64_t>(10e9));
  EXPECT_EQ(ekf.external_xy_t0_ns(), t0);
}