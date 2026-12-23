/**
 * NAM-A3.6a.2 — matched S0/S1/S2 lifecycle replay (identical inputs).
 * Representative multi-second stream; not a substitute for live Webots.
 */

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <string>
#include <tuple>
#include <vector>

#include <gtest/gtest.h>

#include "camera_model.hpp"
#include "nam_config.hpp"
#include "navigation_lifecycle.hpp"
#include "quaternion_math.hpp"
#include "timestamp.hpp"
#include "timestamped_navigation_measurements.hpp"

using nam::ActivationRequestStatus;
using nam::CameraEvent;
using nam::CameraModelConfig;
using nam::LifecyclePhase;
using nam::MeasurementIdentity;
using nam::NamConfig;
using nam::NavigationLifecycle;
using nam::Timestamp;
using nam::TimestampedAltitude;
using nam::TimestampedAttitude;
using nam::TimestampedPositionXy;
using nam::make_default_slam_payload_camera_model;
using nam::quat_exp_map;
using nam::quat_identity;
using nam::quat_multiply;

namespace
{

constexpr Timestamp kMs = 1000000LL;

std::string artifacts_dir()
{
  std::string dir;
  if (const char * e = std::getenv("NAM_A36A2_ARTIFACTS_DIR")) {
    dir = e;
  } else {
    dir = "docs/nam-a3-6a-2/artifacts/matched";
  }
  (void)std::system(("mkdir -p \"" + dir + "\"").c_str());
  return dir;
}

arma::mat::fixed<3, 3> eye3(double s = 1.0)
{
  arma::mat::fixed<3, 3> M;
  M.eye();
  M *= s;
  return M;
}

NamConfig base_cfg(bool cycle, bool camera)
{
  NamConfig c = NamConfig::ShippedDefaults();
  c.lifecycle.Initialization_mode = 1;  // historical preferred; use inst for speed
  c.lifecycle.Initialization_mode = 0;
  c.lifecycle.Position_initialization_mode = 1;  // XY+alt
  c.lifecycle.Initialization_sync_tolerance_ms = 50.0;
  c.measurement_buffering.Measurement_reorder_window_ms = 40.0;
  c.estimator_cycle.Estimator_cycle_enable = cycle;
  c.estimator_cycle.Estimator_cycle_frequency_Hz = 50.0;
  c.attitude_scheduling.attitude_update_frequency_hz = 50.0;
  c.camera_time_prior.Camera_prior_enable = camera;
  c.camera_time_prior.Camera_prior_mode = 0;
  c.historical_attitude.Initialization_attitude_history_min_samples = 2;
  c.historical_attitude.Initialization_attitude_history_min_span_s = 0.01;
  c.historical_position.Initialization_position_history_min_samples = 2;
  c.historical_position.Initialization_position_history_min_span_s = 0.01;
  c.process_noise.sigma_accel = 4.0;
  c.process_noise.sigma_alpha = 0.25;
  EXPECT_TRUE(c.is_valid());
  return c;
}

struct StreamResult
{
  double final_x{0};
  double final_y{0};
  double final_z{0};
  arma::mat P;
  Timestamp t_est{0};
  std::uint64_t cycles{0};
  std::uint64_t att_sel{0};
  std::uint64_t xy_sel{0};
  std::uint64_t alt_sel{0};
  std::uint64_t acq{0};
  std::uint64_t tail{0};
  std::uint64_t proc_pred{0};
  std::uint64_t cam_priors{0};
  std::uint64_t rep_viol{0};
  double sum_dt{0};
  double sum_dt2{0};
  std::vector<double> x_traj;
  std::vector<double> y_traj;
  std::vector<Timestamp> t_traj;
};

StreamResult run_stream(bool cycle, bool camera, const std::string & tag)
{
  NavigationLifecycle life(base_cfg(cycle, camera));
  const Timestamp t0 = 100000 * kMs;
  // Instantaneous init set
  auto make_att = [](Timestamp t, std::uint64_t id, const arma::vec::fixed<4> & q) {
    TimestampedAttitude a;
    a.stamp = t;
    a.q_WB = q;
    a.R_theta = eye3(0.01);
    a.identity = MeasurementIdentity{1, id};
    return a;
  };
  auto make_xy = [](Timestamp t, std::uint64_t id, double x, double y) {
    TimestampedPositionXy m;
    m.stamp = t;
    m.z_xy = arma::vec::fixed<2>({x, y});
    m.R_xy = arma::mat::fixed<2, 2>();
    m.R_xy->eye();
    (*m.R_xy) *= 0.25;
    m.identity = MeasurementIdentity{2, id};
    return m;
  };
  auto make_alt = [](Timestamp t, std::uint64_t id, double z) {
    TimestampedAltitude m;
    m.stamp = t;
    m.altitude = z;
    m.altitude_variance = 0.05;
    m.identity = MeasurementIdentity{3, id};
    return m;
  };

  const arma::vec::fixed<4> q0 = quat_identity();
  life.submit(make_att(t0 - 20 * kMs, 1, q0));
  life.submit(make_xy(t0 - 20 * kMs, 1, 0.0, 0.0));
  life.submit(make_alt(t0 - 20 * kMs, 1, 10.0));
  life.submit(make_att(t0, 2, q0));
  life.submit(make_xy(t0, 2, 0.0, 0.0));
  life.submit(make_alt(t0, 2, 10.0));
  life.flush();
  EXPECT_EQ(
    life.request_activation().status, ActivationRequestStatus::InitializedNow);

  CameraModelConfig model = make_default_slam_payload_camera_model();
  model.generation = 1;
  std::uint64_t obs = 10;
  std::uint64_t cam_id = 1;
  // 5 s representative: accel then cruise then turn-like yaw, AHRS 125 Hz,
  // XY/alt 31.25 Hz, camera ~15 Hz when enabled.
  const Timestamp t_end = t0 + 5000 * kMs;
  for (Timestamp t = t0 + 8 * kMs; t <= t_end; t += 8 * kMs) {
    const double tau = static_cast<double>(t - t0) * 1e-9;
    arma::vec::fixed<3> yaw_vec({0.0, 0.0, 0.15 * tau});
    arma::vec::fixed<4> dq, q;
    EXPECT_TRUE(quat_exp_map(yaw_vec, dq));
    q = quat_multiply(dq, q0);
    life.submit(make_att(t, obs++, q));
    if (((t - t0) % (32 * kMs)) == 0) {
      const double x = 2.0 * tau + 0.3 * tau * tau;  // accel then linearish
      const double y = 0.5 * std::sin(0.4 * tau);
      life.submit(make_xy(t, obs++, x, y));
      life.submit(make_alt(t, obs++, 10.0 + 0.05 * tau));
    }
    if (camera && ((t - t0) % (64 * kMs)) == 0) {
      CameraEvent ce;
      ce.acquisition_stamp = t;
      ce.sequence = cam_id;
      ce.calibration_generation = 1;
      ce.event_id = cam_id++;
      life.admit_camera_event(ce, model);
    }
  }
  life.flush();
  life.advance_watermark(t_end + 50 * kMs);

  StreamResult r;
  r.final_x = life.state().position_world()(0);
  r.final_y = life.state().position_world()(1);
  r.final_z = life.state().position_world()(2);
  r.P = life.covariance();
  r.t_est = life.estimator_timestamp();
  const auto cd = life.diagnostics().estimator_cycle;
  const auto pd = life.processor().diagnostics();
  r.cycles = cd.cycles_completed;
  r.att_sel = cd.selected_attitude ? cd.selected_attitude : pd.selected_attitude;
  r.xy_sel = cd.selected_horizontal_position
               ? cd.selected_horizontal_position
               : pd.selected_pos_xy;
  r.alt_sel = cd.selected_altitude ? cd.selected_altitude : pd.selected_altitude;
  r.acq = cd.acquisition_alignment_predictions;
  r.tail = cd.tail_predictions;
  r.proc_pred = pd.successful_predictions;
  r.cam_priors = life.diagnostics().camera_prior.priors_ok;
  r.rep_viol = cd.repeated_modality_violations;
  r.sum_dt = cycle ? cd.sum_predict_dt_s : pd.sum_predict_dt_s;
  r.sum_dt2 = cd.sum_predict_dt2_s2;
  r.x_traj.push_back(r.final_x);
  r.y_traj.push_back(r.final_y);
  r.t_traj.push_back(r.t_est);
  (void)tag;
  return r;
}

}  // namespace

TEST(NamA36a2Matched, S0S1S2IndependentAndSched)
{
  auto s0 = run_stream(false, false, "S0");
  auto s1 = run_stream(true, false, "S1");
  auto s2 = run_stream(true, true, "S2");

  // S1 vs S2: temporary priors must not mutate authoritative nav.
  EXPECT_NEAR(s1.final_x, s2.final_x, 1e-9);
  EXPECT_NEAR(s1.final_y, s2.final_y, 1e-9);
  EXPECT_NEAR(s1.final_z, s2.final_z, 1e-9);
  EXPECT_EQ(s1.t_est, s2.t_est);
  EXPECT_EQ(s1.att_sel, s2.att_sel);
  EXPECT_EQ(s1.xy_sel, s2.xy_sel);
  EXPECT_EQ(s1.acq, s2.acq);
  EXPECT_EQ(s1.tail, s2.tail);
  EXPECT_EQ(s1.proc_pred, s2.proc_pred);
  EXPECT_LT(arma::norm(s1.P - s2.P), 1e-8);
  EXPECT_GT(s2.cam_priors, 0u);
  EXPECT_EQ(s1.rep_viol, 0u);
  EXPECT_EQ(s2.rep_viol, 0u);

  // S1 regular cycle ~50 Hz over ~5 s
  EXPECT_GE(s1.cycles, 240u);
  EXPECT_LE(s1.cycles, 260u);
  EXPECT_EQ(s0.cycles, 0u);
  EXPECT_GT(s1.proc_pred, 0u);

  std::ofstream f(artifacts_dir() + "/matched_s0_s1_s2.csv");
  f << "strategy,cycles,att_sel,xy_sel,alt_sel,acq,tail,proc_pred,cam_priors,"
       "rep_viol,sum_dt,sum_dt2,final_x,final_y,final_z,t_est\n";
  auto row = [&](const char * name, const StreamResult & r) {
    f << name << ',' << r.cycles << ',' << r.att_sel << ',' << r.xy_sel << ','
      << r.alt_sel << ',' << r.acq << ',' << r.tail << ',' << r.proc_pred << ','
      << r.cam_priors << ',' << r.rep_viol << ',' << r.sum_dt << ',' << r.sum_dt2
      << ',' << r.final_x << ',' << r.final_y << ',' << r.final_z << ','
      << r.t_est << '\n';
  };
  row("S0", s0);
  row("S1", s1);
  row("S2", s2);
  f.close();

  std::ofstream ind(artifacts_dir() + "/s1_s2_independence.json");
  ind << "{\n"
      << "  \"dx\": " << (s1.final_x - s2.final_x) << ",\n"
      << "  \"dy\": " << (s1.final_y - s2.final_y) << ",\n"
      << "  \"dz\": " << (s1.final_z - s2.final_z) << ",\n"
      << "  \"dt_est\": " << (s1.t_est - s2.t_est) << ",\n"
      << "  \"P_fro_diff\": " << arma::norm(s1.P - s2.P) << ",\n"
      << "  \"s2_cam_priors\": " << s2.cam_priors << "\n"
      << "}\n";
  ind.close();

  std::cout << "NAM_A36A2_MATCHED S0_pred=" << s0.proc_pred
            << " S1_cycles=" << s1.cycles << " S1_pred=" << s1.proc_pred
            << " S2_priors=" << s2.cam_priors
            << " dx=" << (s1.final_x - s2.final_x) << std::endl;
}
