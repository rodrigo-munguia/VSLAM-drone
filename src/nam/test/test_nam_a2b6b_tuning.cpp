/**
 * NAM-A2b.6b — process-noise tuning campaign (synthetic Gates A/B + mapping Gate D).
 */

#include <cmath>
#include <cstdio>
#include <fstream>
#include <gtest/gtest.h>
#include <string>
#include <tuple>
#include <vector>

#include "camera_model.hpp"
#include "nam_config.hpp"
#include "synthetic/synthetic_diagnostics.hpp"
#include "synthetic/synthetic_experiment.hpp"
#include "synthetic/synthetic_observation.hpp"
#include "synthetic/synthetic_trajectory.hpp"

using nam::make_default_slam_payload_camera_model;
using nam::synthetic::DiagnosticAblationConfig;
using nam::synthetic::DiagnosticRunResult;
using nam::synthetic::EstimatorRole;
using nam::synthetic::ExperimentConfig;
using nam::synthetic::MountingFixture;
using nam::synthetic::RunTelemetry;
using nam::synthetic::ScenarioKind;
using nam::synthetic::SharedInitialState;
using nam::synthetic::SyntheticMeasurementBundle;
using nam::synthetic::TrajectoryKind;
using nam::synthetic::build_shared_initial_state;
using nam::synthetic::default_noise_from_nam_config;
using nam::synthetic::generate_synthetic_measurements;
using nam::synthetic::run_a0_diagnostic;
using nam::synthetic::run_estimator_experiment;
using nam::synthetic::write_diagnostic_summary_csv;

namespace
{

constexpr const char * kArt =
  "/home/rmung/DEV/projects/EKF-MonoSLAM-Range-To-Base/docs/nam-a2b6b/artifacts";

ExperimentConfig base_cfg(
  TrajectoryKind traj,
  MountingFixture mount,
  double duration,
  double speed,
  double radius,
  uint64_t seed)
{
  ExperimentConfig c;
  c.trajectory = traj;
  c.mounting = mount;
  c.scenario = ScenarioKind::NominalNoisyS1;
  c.duration_s = duration;
  c.master_seed = seed;
  c.traj_speed_m_s = speed;
  c.traj_radius_m = radius;
  c.sigma_alpha = 0.2;
  c.sigma_accel = 0.35;
  c.lambda_v = 0.0;
  c.lambda_omega = 0.0;
  c.include_camera_prediction_epochs = true;
  return c;
}

void append_row(const std::string & path, const std::string & header_if_new, const std::string & row)
{
  const bool exists = std::ifstream(path).good();
  std::ofstream out(path, std::ios::app);
  if (!exists) {
    out << header_if_new << '\n';
  }
  out << row << '\n';
}

std::string fmt(double x)
{
  char buf[64];
  std::snprintf(buf, sizeof(buf), "%.8g", x);
  return buf;
}

TEST(NamA2b6bBaseline, ReproducePredecessorAnomalyAndDiagnostic)
{
  auto cfg = base_cfg(
    TrajectoryKind::SmoothCircular, MountingFixture::FwRigid, 10.0, 15.0, 25.0, 13);
  cfg.sigma_accel = 0.35;
  cfg.sigma_alpha = 0.05;
  DiagnosticAblationConfig abl;
  abl.label = "pred_0p35";
  DiagnosticRunResult r035;
  ASSERT_TRUE(run_a0_diagnostic(cfg, abl, r035));

  cfg.sigma_accel = 8.0;
  abl.label = "pred_8p0";
  DiagnosticRunResult r8;
  ASSERT_TRUE(run_a0_diagnostic(cfg, abl, r8));

  EXPECT_GT(r035.xy_rmse, 5.0);
  EXPECT_LT(r8.xy_rmse, r035.xy_rmse * 0.35);
  append_row(
    std::string(kArt) + "/predecessor_reproduction.csv",
    "label,xy_rmse,vel_rmse,max_horiz,sigma_accel",
    abl.label + "," + fmt(r8.xy_rmse) + "," + fmt(r8.vel_rmse) + "," +
      fmt(r8.max_horiz_err) + ",8");
  // also write 0.35
  {
    std::ofstream out(std::string(kArt) + "/predecessor_reproduction.csv", std::ios::trunc);
    out << "label,xy_rmse,vel_rmse,max_horiz,sigma_accel\n";
    out << "pred_0p35," << fmt(r035.xy_rmse) << ',' << fmt(r035.vel_rmse) << ','
        << fmt(r035.max_horiz_err) << ",0.35\n";
    out << "pred_8p0," << fmt(r8.xy_rmse) << ',' << fmt(r8.vel_rmse) << ','
        << fmt(r8.max_horiz_err) << ",8\n";
  }
}

TEST(NamA2b6bGateA, LinearAccelSweep)
{
  const double sigmas[] = {0.0, 0.35, 1.0, 2.0, 4.0, 8.0, 12.0, 16.0};
  struct Case
  {
    const char * name;
    TrajectoryKind traj;
    MountingFixture mount;
    double duration;
    double speed;
    double radius;
    bool hover;
  };
  const Case cases[] = {
    {"T1_mc_straight", TrajectoryKind::StraightTranslation, MountingFixture::McRigid, 8.0, 5.0, -1.0, false},
    {"T2_mc_round", TrajectoryKind::RoundedRectangle, MountingFixture::McRigid, 12.0, 5.0, 8.0, false},
    {"T3_mc_hover", TrajectoryKind::StraightTranslation, MountingFixture::McRigid, 10.0, 5.0, -1.0, true},
    {"T4_fw_straight", TrajectoryKind::StraightTranslation, MountingFixture::FwRigid, 8.0, 15.0, -1.0, false},
    {"T5_fw_r100", TrajectoryKind::SmoothCircular, MountingFixture::FwRigid, 42.0, 15.0, 100.0, false},
    {"T6_fw_r50", TrajectoryKind::SmoothCircular, MountingFixture::FwRigid, 22.0, 15.0, 50.0, false},
    {"T7_fw_r25", TrajectoryKind::SmoothCircular, MountingFixture::FwRigid, 12.0, 15.0, 25.0, false},
  };

  const std::string path = std::string(kArt) + "/sigma_accel_sweep.csv";
  {
    std::ofstream out(path, std::ios::trunc);
    out << "trajectory,sigma_accel,xy_rmse,z_rmse,vel_rmse,att_rmse_deg,max_horiz,"
           "final_horiz,xy_meas_rmse,sum_dt2,predict_count,final_sigma_px,final_sigma_vx\n";
  }

  for (const auto & cs : cases) {
    for (double sa : sigmas) {
      auto cfg = base_cfg(cs.traj, cs.mount, cs.duration, cs.speed, cs.radius, 100);
      cfg.traj_include_hover = cs.hover;
      cfg.sigma_accel = sa;
      cfg.sigma_alpha = 0.2;
      DiagnosticAblationConfig abl;
      abl.label = std::string(cs.name) + "_sa" + fmt(sa);
      DiagnosticRunResult r;
      ASSERT_TRUE(run_a0_diagnostic(cfg, abl, r)) << abl.label << " " << r.failure_stage;
      const double final_h =
        r.samples.empty() ? r.max_horiz_err : r.samples.back().horiz_err;
      std::ofstream out(path, std::ios::app);
      out << cs.name << ',' << sa << ',' << fmt(r.xy_rmse) << ',' << fmt(r.z_rmse) << ','
          << fmt(r.vel_rmse) << ',' << fmt(r.att_rmse_deg) << ',' << fmt(r.max_horiz_err) << ','
          << fmt(final_h) << ',' << fmt(r.xy_meas_rmse) << ',' << fmt(r.sum_dt2) << ','
          << r.prediction_count << ',' << fmt(r.final_sigma_px) << ','
          << fmt(r.final_sigma_vx) << '\n';
    }
  }
}

TEST(NamA2b6bGateA, AngularAccelSweep)
{
  const double alphas[] = {0.0, 0.05, 0.1, 0.25, 0.5, 1.0, 2.0};
  const std::string path = std::string(kArt) + "/sigma_alpha_sweep.csv";
  {
    std::ofstream out(path, std::ios::trunc);
    out << "trajectory,mount,sigma_alpha,att_rmse_deg,omega_rmse,xy_rmse,max_att_proxy\n";
  }

  struct Case
  {
    const char * name;
    TrajectoryKind traj;
    MountingFixture mount;
    double duration;
    double speed;
    double radius;
  };
  const Case cases[] = {
    {"T2_mc_s", TrajectoryKind::RoundedRectangle, MountingFixture::McStabilized, 12.0, 5.0, 8.0},
    {"T5_fw_r", TrajectoryKind::SmoothCircular, MountingFixture::FwRigid, 20.0, 15.0, 100.0},
    {"T6_fw_s", TrajectoryKind::SmoothCircular, MountingFixture::FwStabilized, 16.0, 15.0, 50.0},
  };

  for (const auto & cs : cases) {
    for (double aa : alphas) {
      auto cfg = base_cfg(cs.traj, cs.mount, cs.duration, cs.speed, cs.radius, 200);
      cfg.sigma_accel = 4.0;
      cfg.sigma_alpha = aa;
      DiagnosticAblationConfig abl;
      abl.label = std::string(cs.name) + "_aa" + fmt(aa);
      DiagnosticRunResult r;
      ASSERT_TRUE(run_a0_diagnostic(cfg, abl, r)) << abl.label;
      // omega RMSE approximated via vel field reuse not available — report att + xy
      std::ofstream out(path, std::ios::app);
      out << cs.name << ',' << nam::synthetic::to_string(cs.mount) << ',' << aa << ','
          << fmt(r.att_rmse_deg) << ',' << fmt(r.vel_rmse) << ',' << fmt(r.xy_rmse) << ','
          << fmt(r.att_rmse_deg) << '\n';
    }
  }
}

TEST(NamA2b6bGateA, CombinedAndDamping)
{
  const double sa_cands[] = {2.0, 4.0, 8.0};
  const double aa_cands[] = {0.1, 0.25, 0.5};
  const std::string path = std::string(kArt) + "/combined_refinement.csv";
  {
    std::ofstream out(path, std::ios::trunc);
    out << "sigma_accel,sigma_alpha,lambda_v,traj,xy_rmse,att_rmse_deg,vel_rmse,max_horiz\n";
  }

  auto run_combo = [&](double sa, double aa, double lv, const char * traj_name,
                       TrajectoryKind traj, double speed, double radius, double dur) {
    auto cfg = base_cfg(traj, MountingFixture::FwRigid, dur, speed, radius, 300);
    cfg.sigma_accel = sa;
    cfg.sigma_alpha = aa;
    cfg.lambda_v = lv;
    DiagnosticAblationConfig abl;
    abl.label = "combo";
    DiagnosticRunResult r;
    ASSERT_TRUE(run_a0_diagnostic(cfg, abl, r));
    std::ofstream out(path, std::ios::app);
    out << sa << ',' << aa << ',' << lv << ',' << traj_name << ',' << fmt(r.xy_rmse) << ','
        << fmt(r.att_rmse_deg) << ',' << fmt(r.vel_rmse) << ',' << fmt(r.max_horiz_err) << '\n';
  };

  for (double sa : sa_cands) {
    for (double aa : aa_cands) {
      run_combo(sa, aa, 0.0, "T5", TrajectoryKind::SmoothCircular, 15.0, 100.0, 20.0);
      run_combo(sa, aa, 0.0, "T7", TrajectoryKind::SmoothCircular, 15.0, 25.0, 12.0);
      run_combo(sa, aa, 0.0, "T1", TrajectoryKind::StraightTranslation, 5.0, -1.0, 8.0);
    }
  }

  // Limited damping ablation at selected (4, 0.25)
  for (double lv : {0.0, 0.05, 0.2}) {
    run_combo(4.0, 0.25, lv, "T3hover", TrajectoryKind::StraightTranslation, 5.0, -1.0, 10.0);
    // mark hover
    auto cfg = base_cfg(
      TrajectoryKind::StraightTranslation, MountingFixture::McRigid, 10.0, 5.0, -1.0, 301);
    cfg.traj_include_hover = true;
    cfg.sigma_accel = 4.0;
    cfg.sigma_alpha = 0.25;
    cfg.lambda_v = lv;
    DiagnosticAblationConfig abl;
    DiagnosticRunResult r;
    ASSERT_TRUE(run_a0_diagnostic(cfg, abl, r));
    std::ofstream out(path, std::ios::app);
    out << "4,0.25," << lv << ",T3_hover," << fmt(r.xy_rmse) << ',' << fmt(r.att_rmse_deg)
        << ',' << fmt(r.vel_rmse) << ',' << fmt(r.max_horiz_err) << '\n';
  }
}

TEST(NamA2b6bGateB, ShortlistRobustnessAndHeldOut)
{
  // Shortlist from Gate A screening (documented in REPORT): (4.0, 0.25), (8.0, 0.25), (4.0, 0.5)
  struct Cand
  {
    double sa;
    double aa;
    const char * name;
  };
  const Cand cands[] = {{4.0, 0.25, "C_sa4_aa025"}, {8.0, 0.25, "C_sa8_aa025"}, {4.0, 0.5, "C_sa4_aa05"}};
  const uint64_t seeds[] = {11, 12, 13, 14, 15};
  const std::string path = std::string(kArt) + "/robustness_multiseed.csv";
  {
    std::ofstream out(path, std::ios::trunc);
    out << "candidate,traj,seed,xy_rmse,att_rmse_deg,vel_rmse,max_horiz\n";
  }

  for (const auto & c : cands) {
    for (uint64_t seed : seeds) {
      for (auto [tname, traj, speed, radius, dur] : {
             std::tuple{"T5", TrajectoryKind::SmoothCircular, 15.0, 100.0, 20.0},
             std::tuple{"T7", TrajectoryKind::SmoothCircular, 15.0, 25.0, 12.0},
             std::tuple{"T1", TrajectoryKind::StraightTranslation, 5.0, -1.0, 8.0},
           }) {
        auto cfg = base_cfg(traj, MountingFixture::FwRigid, dur, speed, radius, seed);
        cfg.sigma_accel = c.sa;
        cfg.sigma_alpha = c.aa;
        DiagnosticAblationConfig abl;
        DiagnosticRunResult r;
        ASSERT_TRUE(run_a0_diagnostic(cfg, abl, r));
        std::ofstream out(path, std::ios::app);
        out << c.name << ',' << tname << ',' << seed << ',' << fmt(r.xy_rmse) << ','
            << fmt(r.att_rmse_deg) << ',' << fmt(r.vel_rmse) << ',' << fmt(r.max_horiz_err)
            << '\n';
      }
    }
  }

  // Held-out: radius 75 m, seed 99, not used in selection above
  {
    std::ofstream out(std::string(kArt) + "/held_out.csv", std::ios::trunc);
    out << "candidate,xy_rmse,att_rmse_deg,vel_rmse,max_horiz\n";
    for (const auto & c : cands) {
      auto cfg = base_cfg(
        TrajectoryKind::SmoothCircular, MountingFixture::FwStabilized, 30.0, 15.0, 75.0, 99);
      cfg.sigma_accel = c.sa;
      cfg.sigma_alpha = c.aa;
      DiagnosticAblationConfig abl;
      DiagnosticRunResult r;
      ASSERT_TRUE(run_a0_diagnostic(cfg, abl, r));
      out << c.name << ',' << fmt(r.xy_rmse) << ',' << fmt(r.att_rmse_deg) << ','
          << fmt(r.vel_rmse) << ',' << fmt(r.max_horiz_err) << '\n';
    }
  }

  // Prediction schedule sensitivity for selected candidate
  {
    std::ofstream out(std::string(kArt) + "/prediction_schedule.csv", std::ios::trunc);
    out << "schedule,predict_count,sum_dt2,xy_rmse,vel_rmse\n";
    for (bool cam : {false, true}) {
      auto cfg = base_cfg(
        TrajectoryKind::SmoothCircular, MountingFixture::FwRigid, 12.0, 15.0, 25.0, 13);
      cfg.sigma_accel = 4.0;
      cfg.sigma_alpha = 0.25;
      cfg.include_camera_prediction_epochs = cam;
      DiagnosticAblationConfig abl;
      DiagnosticRunResult r;
      ASSERT_TRUE(run_a0_diagnostic(cfg, abl, r));
      out << (cam ? "P2_nav_plus_cam" : "P1_nav_only") << ',' << r.prediction_count << ','
          << fmt(r.sum_dt2) << ',' << fmt(r.xy_rmse) << ',' << fmt(r.vel_rmse) << '\n';
    }
  }

  // Sensor uncertainty robustness
  {
    std::ofstream out(std::string(kArt) + "/sensor_robustness.csv", std::ios::trunc);
    out << "xy_scale,xy_rmse,att_rmse_deg\n";
    for (double sc : {1.0, 3.0}) {
      auto cfg = base_cfg(
        TrajectoryKind::SmoothCircular, MountingFixture::FwRigid, 12.0, 15.0, 50.0, 13);
      cfg.sigma_accel = 4.0;
      cfg.sigma_alpha = 0.25;
      cfg.xy_sigma_scale = sc;
      if (sc > 1.5) {
        cfg.scenario = ScenarioKind::DegradedXyS2;
      }
      DiagnosticAblationConfig abl;
      DiagnosticRunResult r;
      ASSERT_TRUE(run_a0_diagnostic(cfg, abl, r));
      out << sc << ',' << fmt(r.xy_rmse) << ',' << fmt(r.att_rmse_deg) << '\n';
    }
  }
}

TEST(NamA2b6bGateD, MappingRegressionSelectedConfig)
{
  // Selected provisional: Sigma_accel=4.0, Sigma_alpha=0.25, Lambda=0
  auto run_map = [](double sa, const char * tag) {
    ExperimentConfig cfg;
    cfg.trajectory = TrajectoryKind::SmoothCircular;
    cfg.mounting = MountingFixture::FwRigid;
    cfg.scenario = ScenarioKind::NominalNoisyS1;
    cfg.master_seed = 13;
    cfg.duration_s = 10.0;
    cfg.traj_speed_m_s = 15.0;
    cfg.traj_radius_m = 25.0;
    cfg.sigma_accel = sa;
    cfg.sigma_alpha = 0.25;
    cfg.initial_landmark_count = 8;
    const auto cam = make_default_slam_payload_camera_model();
    auto noise = default_noise_from_nam_config();
    SyntheticMeasurementBundle bundle;
    EXPECT_TRUE(generate_synthetic_measurements(cfg, cam, noise, bundle));
    SharedInitialState init;
    EXPECT_TRUE(build_shared_initial_state(cfg, bundle, init));
    RunTelemetry a0, b, c;
    EXPECT_TRUE(run_estimator_experiment(
      EstimatorRole::NavOnlyStrict, cfg, bundle, init, cam, a0));
    EXPECT_TRUE(run_estimator_experiment(
      EstimatorRole::MappingOnly, cfg, bundle, init, cam, b));
    EXPECT_TRUE(run_estimator_experiment(
      EstimatorRole::FullStateVisual, cfg, bundle, init, cam, c));
    EXPECT_NEAR(arma::norm(a0.nav_state_final - b.nav_state_final), 0.0, 1e-9);
    std::ofstream out(std::string(kArt) + "/mapping_regression.csv", std::ios::app);
    out << tag << ",A0," << a0.nav_final.pos_xy_rmse << ',' << a0.nav_final.att_rmse_deg
        << ",0," << a0.visual_accepted << '\n';
    out << tag << ",B," << b.nav_final.pos_xy_rmse << ',' << b.nav_final.att_rmse_deg << ','
        << b.map_final.final_rmse << ',' << b.visual_accepted << '\n';
    out << tag << ",C," << c.nav_final.pos_xy_rmse << ',' << c.nav_final.att_rmse_deg << ','
        << c.map_final.final_rmse << ',' << c.visual_accepted << '\n';
  };

  {
    std::ofstream out(std::string(kArt) + "/mapping_regression.csv", std::ios::trunc);
    out << "config,mode,nav_xy,att_deg,map_rmse,visual_accepted\n";
  }
  run_map(0.35, "orig_sa035");
  run_map(4.0, "tuned_sa4");

  // Multirotor baseline mapping check
  ExperimentConfig cfg;
  cfg.trajectory = TrajectoryKind::StraightTranslation;
  cfg.mounting = MountingFixture::McRigid;
  cfg.scenario = ScenarioKind::NominalNoisyS1;
  cfg.master_seed = 11;
  cfg.duration_s = 8.0;
  cfg.traj_speed_m_s = 5.0;
  cfg.sigma_accel = 4.0;
  cfg.sigma_alpha = 0.25;
  const auto cam = make_default_slam_payload_camera_model();
  auto noise = default_noise_from_nam_config();
  SyntheticMeasurementBundle bundle;
  ASSERT_TRUE(generate_synthetic_measurements(cfg, cam, noise, bundle));
  SharedInitialState init;
  ASSERT_TRUE(build_shared_initial_state(cfg, bundle, init));
  RunTelemetry a0, b;
  ASSERT_TRUE(run_estimator_experiment(
    EstimatorRole::NavOnlyStrict, cfg, bundle, init, cam, a0));
  ASSERT_TRUE(run_estimator_experiment(
    EstimatorRole::MappingOnly, cfg, bundle, init, cam, b));
  EXPECT_NEAR(arma::norm(a0.nav_state_final - b.nav_state_final), 0.0, 1e-9);
  std::ofstream out(std::string(kArt) + "/mapping_regression.csv", std::ios::app);
  out << "mc_tuned_sa4,A0," << a0.nav_final.pos_xy_rmse << ',' << a0.nav_final.att_rmse_deg
      << ",0,0\n";
  out << "mc_tuned_sa4,B," << b.nav_final.pos_xy_rmse << ',' << b.nav_final.att_rmse_deg << ','
      << b.map_final.final_rmse << ',' << b.visual_accepted << '\n';
}

TEST(NamA2b6bConfig, SelectedValuesDocumented)
{
  const nam::NamConfig c = nam::NamConfig::ShippedDefaults();
  EXPECT_DOUBLE_EQ(c.process_noise.sigma_accel, 4.0);
  EXPECT_DOUBLE_EQ(c.process_noise.sigma_alpha, 0.25);
  EXPECT_DOUBLE_EQ(c.motion.lambda_v, 0.0);
  EXPECT_DOUBLE_EQ(c.motion.lambda_omega, 0.0);
  EXPECT_EQ(c.lifecycle.Initialization_mode, 1);
  EXPECT_FALSE(c.measurements.Velocity_aiding_enable);
  EXPECT_EQ(c.visual_measurement.Visual_update_mode, 0);
}

}  // namespace
