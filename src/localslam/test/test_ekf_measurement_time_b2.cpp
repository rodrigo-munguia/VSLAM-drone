/**
 * LSLAM-TIME-B2: measurement-time path temporal behavior (deterministic).
 */

#include <cmath>
#include <thread>

#include <gtest/gtest.h>

#include "ekf.hpp"
#include "localslam_types.hpp"
#include "parameters.hpp"
#include "slam_identity.hpp"
#include "time_diag.hpp"
#include "timestamp.hpp"

namespace
{

parameters make_par()
{
  parameters par{};
  par.Robot_state_size = 13;
  par.Attitude_update = true;
  par.Altitude_update = false;
  par.Speed_update = false;
  par.Visual_update = false;
  par.Rangetobase_update = false;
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
  par.Sigma_w = 0.05;
  par.Sigma_a = 0.5;
  par.Sigma_att_update = 0.001;
  par.Sigma_att_yaw_update = par.Sigma_att_update;
  par.Tau_r = 0.5;
  par.Tau_p = 1.0e12;
  par.CL_Compute_Cp_from_start = false;
  par.Mono_cam_cc_u = 320.0;
  par.Mono_cam_cc_v = 240.0;
  par.Mono_cam_fc_u = 500.0;
  par.Mono_cam_fc_v = 500.0;
  par.Mono_cam_alpha_c = 0.0;
  par.Mono_cam_2_robot_pos_x = 0.0;
  par.Mono_cam_2_robot_pos_y = 0.0;
  par.Mono_cam_2_robot_pos_z = 0.0;
  par.Mono_cam_2_robot_axis_x = 0.0;
  par.Mono_cam_2_robot_axis_y = 0.0;
  par.Mono_cam_2_robot_axis_z = 0.0;
  par.Mono_cam_distortions = {0, 0, 0, 0, 0};
  return par;
}

DATA make_attitude_ns(int64_t ns, float yaw = 0.1f)
{
  DATA dat;
  dat.data_type = "attitude";
  dat.time_ns = TimestampNs{ns, true};
  dat.att.time_ns = dat.time_ns;
  dat.att.time = static_cast<long int>(ns / 1000000LL);
  dat.time = dat.att.time;
  dat.att.roll = 0.01f;
  dat.att.pitch = -0.01f;
  dat.att.yaw = yaw;
  return dat;
}

DATA empty_dat()
{
  DATA dat;
  dat.data_type = "";
  return dat;
}

}  // namespace

TEST(EkfMeasurementTimeB2, AuthoritativeStateTimeAfterInit)
{
  parameters par = make_par();
  EKF ekf(par);
  DATA init = make_attitude_ns(1'000'000'000LL);
  ekf.system_init(init);
  ASSERT_TRUE(ekf.get_ekf_initialized_state());
  EXPECT_TRUE(ekf.state_time_authoritative());
  EXPECT_EQ(ekf.state_time().ns, init.time_ns.ns);
}

TEST(EkfMeasurementTimeB2, AuthoritativeSurvivesReferenceIdentityAfterInit)
{
  localslam::time_diag::set_enabled_for_test(true);
  parameters par = make_par();
  EKF ekf(par);
  DATA init = make_attitude_ns(1'000'000'000LL);
  ekf.system_init(init);
  ASSERT_TRUE(ekf.get_ekf_initialized_state());
  slam_identity::UuidBytes sid{};
  ekf.set_reference_identity(sid, 1);
  EXPECT_FALSE(ekf.state_time_authoritative());
  ekf.latch_authoritative_state_time_after_init(init);
  EXPECT_TRUE(ekf.state_time_authoritative());
  EXPECT_TRUE(ekf.measurement_time_path_active());
  DATA forward = make_attitude_ns(1'050'000'000LL);
  ekf.ekf_step(forward);
  EXPECT_GE(localslam::time_diag::test_meas_prop_success_count(), 1u);
  localslam::time_diag::set_enabled_for_test(false);
}

TEST(EkfMeasurementTimeB2, ForwardLateEqualInvalid)
{
  localslam::time_diag::set_enabled_for_test(true);
  parameters par = make_par();
  EKF ekf(par);
  DATA init0 = make_attitude_ns(1'000'000'000LL);
  ekf.system_init(init0);

  DATA forward = make_attitude_ns(1'050'000'000LL);
  ekf.ekf_step(forward);
  EXPECT_EQ(ekf.state_time().ns, forward.time_ns.ns);

  DATA equal = make_attitude_ns(forward.time_ns.ns);
  ekf.ekf_step(equal);
  EXPECT_EQ(ekf.state_time().ns, equal.time_ns.ns);

  DATA late = make_attitude_ns(1'040'000'000LL);
  ekf.ekf_step(late);
  EXPECT_EQ(ekf.state_time().ns, equal.time_ns.ns);
  EXPECT_GE(localslam::time_diag::test_meas_late_count(), 1u);

  DATA legacy_ms = make_attitude_ns(0);
  legacy_ms.time_ns = TimestampNs::Invalid();
  legacy_ms.att.time_ns = TimestampNs::Invalid();
  legacy_ms.time = 1055;  // ms-only acquisition (B1 FromMs → 1.055e9 ns)
  legacy_ms.att.time = legacy_ms.time;
  ekf.ekf_step(legacy_ms);
  EXPECT_EQ(ekf.state_time().ns, 1'055'000'000LL);

  localslam::time_diag::set_enabled_for_test(false);
}

TEST(EkfMeasurementTimeB2, EmptyPollDoesNotAdvanceStateTime)
{
  parameters par = make_par();
  EKF ekf(par);
  DATA init1 = make_attitude_ns(2'000'000'000LL);
  ekf.system_init(init1);
  const int64_t t0 = ekf.state_time().ns;
  DATA empty = empty_dat();
  std::this_thread::sleep_for(std::chrono::milliseconds(5));
  ekf.ekf_step(empty);
  EXPECT_EQ(ekf.state_time().ns, t0);
}

TEST(EkfMeasurementTimeB2, WallDelayIndependence)
{
  parameters par = make_par();
  EKF ekf_a(par);
  EKF ekf_b(par);
  DATA init3 = make_attitude_ns(3'000'000'000LL);
  ekf_a.system_init(init3);
  ekf_b.system_init(init3);

  DATA m1 = make_attitude_ns(3'030'000'000LL, 0.11f);
  DATA m2 = make_attitude_ns(3'060'000'000LL, 0.12f);

  ekf_a.ekf_step(m1);
  std::this_thread::sleep_for(std::chrono::milliseconds(8));
  ekf_a.ekf_step(m2);

  ekf_b.ekf_step(m1);
  ekf_b.ekf_step(m2);

  EXPECT_EQ(ekf_a.state_time().ns, ekf_b.state_time().ns);
  arma::vec::fixed<13> xa;
  arma::mat::fixed<13, 13> Pa;
  arma::vec::fixed<13> xb;
  arma::mat::fixed<13, 13> Pb;
  ekf_a.copy_robot_state_and_cov(xa, Pa);
  ekf_b.copy_robot_state_and_cov(xb, Pb);
  EXPECT_NEAR(arma::norm(xa - xb), 0.0, 1e-12);
  EXPECT_NEAR(arma::norm(Pa - Pb), 0.0, 1e-12);
}

TEST(EkfMeasurementTimeB2, ResetClearsTemporalState)
{
  parameters par = make_par();
  EKF ekf(par);
  DATA init5 = make_attitude_ns(5'000'000'000LL);
  ekf.system_init(init5);
  EXPECT_TRUE(ekf.state_time_authoritative());
  ekf.clear_temporal_state();
  EXPECT_FALSE(ekf.state_time_authoritative());
  EXPECT_FALSE(ekf.state_time().valid);
}

TEST(EkfMeasurementTimeB2, LongGapSubstepsAndResidual)
{
  parameters par = make_par();
  par.Pred_dt_max = 0.02;
  EKF ekf(par);
  DATA init_gap = make_attitude_ns(0LL);
  ekf.system_init(init_gap);
  DATA jump = make_attitude_ns(150'000'000LL);  // 0.15 s forward
  ekf.ekf_step(jump);
  EXPECT_EQ(ekf.state_time().ns, jump.time_ns.ns);
}

TEST(EkfMeasurementTimeB2, AuxiliaryRangeAdvancesStateTimeAfterPropagate)
{
  parameters par = make_par();
  EKF ekf(par);
  DATA init_rng = make_attitude_ns(10'000'000'000LL);
  ekf.system_init(init_rng);
  const int64_t t0 = ekf.state_time().ns;
  DATA range;
  range.data_type = "range";
  range.time_ns = TimestampNs{t0 + 50'000'000LL, true};
  range.range.time_ns = range.time_ns;
  range.range.time = range.time_ns.to_ms();
  range.time = range.range.time;
  ekf.ekf_step(range);
  EXPECT_EQ(ekf.state_time().ns, range.time_ns.ns);
}

TEST(EkfMeasurementTimeB2, InterleavedAuxiliaryWithoutCommitDoesNotGapReject)
{
  localslam::time_diag::set_enabled_for_test(true);
  parameters par = make_par();
  EKF ekf(par);
  DATA init = make_attitude_ns(1'000'000'000LL);
  ekf.system_init(init);
  const int64_t t0 = ekf.state_time().ns;

  for (int i = 1; i <= 80; ++i) {
    DATA range;
    range.data_type = "range";
    range.time_ns = TimestampNs{t0 + static_cast<int64_t>(i) * 800'000'000LL, true};
    range.range.time_ns = range.time_ns;
    range.range.time = range.time_ns.to_ms();
    range.time = range.range.time;
    ekf.ekf_step(range);
    EXPECT_FALSE(localslam::time_diag::test_meas_gap_reject_count());
  }

  DATA att = make_attitude_ns(t0 + 80 * 800'000'000LL);
  ekf.ekf_step(att);
  EXPECT_GE(localslam::time_diag::test_meas_prop_success_count(), 2u);
  EXPECT_EQ(localslam::time_diag::test_meas_gap_reject_count(), 0u);
  localslam::time_diag::set_enabled_for_test(false);
}