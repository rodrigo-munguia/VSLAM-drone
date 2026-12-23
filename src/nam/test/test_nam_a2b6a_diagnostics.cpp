/**
 * NAM-A2b.6a — navigation accuracy root-cause diagnostics (A0-focused).
 */

#include <fstream>
#include <gtest/gtest.h>

#include "camera_model.hpp"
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
using nam::synthetic::audit_circular_truth;
using nam::synthetic::build_shared_initial_state;
using nam::synthetic::default_noise_from_nam_config;
using nam::synthetic::generate_synthetic_measurements;
using nam::synthetic::run_a0_diagnostic;
using nam::synthetic::run_estimator_experiment;
using nam::synthetic::write_diagnostic_summary_csv;
using nam::synthetic::write_trajectory_csv;

namespace
{

constexpr const char * kArt =
  "/home/rmung/DEV/projects/EKF-MonoSLAM-Range-To-Base/docs/nam-a2b6a/artifacts";

ExperimentConfig make_e1()
{
  ExperimentConfig c;
  c.trajectory = TrajectoryKind::StraightTranslation;
  c.mounting = MountingFixture::McRigid;
  c.scenario = ScenarioKind::NominalNoisyS1;
  c.master_seed = 11;
  c.duration_s = 8.0;
  c.sigma_alpha = 0.05;
  c.sigma_accel = 0.25;
  return c;
}

ExperimentConfig make_e3()
{
  ExperimentConfig c;
  c.trajectory = TrajectoryKind::SmoothCircular;
  c.mounting = MountingFixture::FwRigid;
  c.scenario = ScenarioKind::NominalNoisyS1;
  c.master_seed = 13;
  c.duration_s = 10.0;
  c.sigma_alpha = 0.05;
  c.sigma_accel = 0.35;
  return c;
}

ExperimentConfig make_e4()
{
  ExperimentConfig c = make_e3();
  c.mounting = MountingFixture::FwStabilized;
  c.scenario = ScenarioKind::DegradedXyS2;
  c.master_seed = 14;
  c.xy_sigma_scale = 3.0;
  return c;
}

TEST(NamA2b6aTruthAudit, CircularKinematicsConsistent)
{
  nam::synthetic::TrajectoryTruthAudit a;
  ASSERT_TRUE(audit_circular_truth(a));
  EXPECT_NEAR(a.radius_m, 25.0, 1e-12);
  EXPECT_NEAR(a.speed_m_s, 15.0, 1e-12);
  EXPECT_NEAR(a.centripetal_accel_m_s2, 9.0, 1e-9);
  EXPECT_TRUE(a.velocity_consistent);
  EXPECT_TRUE(a.accel_consistent);
  EXPECT_LT(a.max_v_consistency_err, 1e-3);
  EXPECT_LT(a.max_ac_model_err, 0.05);
}

TEST(NamA2b6aBaseline, ReproduceE1E3E4A0AndWriteArtifacts)
{
  DiagnosticAblationConfig baseline;
  baseline.label = "E1_A0_baseline";
  DiagnosticRunResult e1;
  ASSERT_TRUE(run_a0_diagnostic(make_e1(), baseline, e1));
  ASSERT_TRUE(write_trajectory_csv(std::string(kArt) + "/e1_baseline_trajectory.csv", e1));

  baseline.label = "E3_A0_baseline";
  DiagnosticRunResult e3;
  ASSERT_TRUE(run_a0_diagnostic(make_e3(), baseline, e3));
  ASSERT_TRUE(write_trajectory_csv(std::string(kArt) + "/e3_baseline_trajectory.csv", e3));

  baseline.label = "E4_A0_baseline";
  DiagnosticRunResult e4;
  ASSERT_TRUE(run_a0_diagnostic(make_e4(), baseline, e4));
  ASSERT_TRUE(write_trajectory_csv(std::string(kArt) + "/e4_baseline_trajectory.csv", e4));

  // Campaign reported *final* horizontal error ≈ XY RMSE label; E3 ≈ 13.6 m.
  EXPECT_GT(e3.samples.back().horiz_err, 5.0);
  EXPECT_LT(e1.samples.back().horiz_err, 1.0);
  EXPECT_GT(e3.xy_rmse, e1.xy_rmse);
  EXPECT_GT(e4.xy_rmse, e3.xy_rmse * 0.5);

  // XY measurements must be accepted at ~25 Hz.
  EXPECT_GT(e3.xy_accepted, 200);
  EXPECT_EQ(e3.xy_rejected, 0);

  // Schedule integrity.
  EXPECT_NEAR(e3.sum_dt, 10.0, 1e-6);
  EXPECT_GT(e3.sum_dt2, 0.0);
  EXPECT_LT(e3.sum_dt2, e3.sum_dt);  // fine partition: sum(dt²) ≪ sum(dt)

  std::vector<DiagnosticRunResult> rows{e1, e3, e4};
  ASSERT_TRUE(write_diagnostic_summary_csv(std::string(kArt) + "/ablation_summary.csv", rows, false));
}

TEST(NamA2b6aAblations, ControlledE3RootCauseMatrix)
{
  const auto e3 = make_e3();
  std::vector<DiagnosticRunResult> rows;

  auto run = [&](const DiagnosticAblationConfig & abl) {
    DiagnosticRunResult r;
    ASSERT_TRUE(run_a0_diagnostic(e3, abl, r)) << abl.label << " " << r.failure_stage;
    ASSERT_TRUE(write_trajectory_csv(
      std::string(kArt) + "/e3_" + abl.label + "_trajectory.csv", r));
    rows.push_back(r);
  };

  DiagnosticAblationConfig a;
  a.label = "A_baseline";
  run(a);

  a = DiagnosticAblationConfig{};
  a.label = "B_exact_xy";
  a.exact_xy_measurements = true;
  run(a);

  a = DiagnosticAblationConfig{};
  a.label = "C_exact_init";
  a.exact_navigation_init = true;
  run(a);

  a = DiagnosticAblationConfig{};
  a.label = "D_straight_matched_speed";
  a.straight_matched_speed = true;
  a.exact_navigation_init = true;
  run(a);

  for (double sa : {1.0, 2.0, 4.0, 8.0}) {
    a = DiagnosticAblationConfig{};
    a.label = "E_sigma_accel_" + std::to_string(static_cast<int>(sa));
    a.sigma_accel = sa;
    run(a);
  }

  a = DiagnosticAblationConfig{};
  a.label = "F_coarser_partition";
  a.schedule_subsample = 8;  // drop intermediate camera-only epochs; keep XY/att/alt
  run(a);

  a = DiagnosticAblationConfig{};
  a.label = "G_velocity_aiding";
  a.enable_velocity_aiding = true;
  a.exact_navigation_init = true;
  run(a);

  ASSERT_TRUE(write_diagnostic_summary_csv(
    std::string(kArt) + "/ablation_summary.csv", rows, true));

  const DiagnosticRunResult * baseline = nullptr;
  const DiagnosticRunResult * sigma8 = nullptr;
  const DiagnosticRunResult * straight = nullptr;
  const DiagnosticRunResult * exact_xy = nullptr;
  for (const auto & r : rows) {
    if (r.label == "A_baseline") {
      baseline = &r;
    }
    if (r.label == "E_sigma_accel_8") {
      sigma8 = &r;
    }
    if (r.label == "D_straight_matched_speed") {
      straight = &r;
    }
    if (r.label == "B_exact_xy") {
      exact_xy = &r;
    }
  }
  ASSERT_NE(baseline, nullptr);
  ASSERT_NE(sigma8, nullptr);
  ASSERT_NE(straight, nullptr);
  ASSERT_NE(exact_xy, nullptr);

  // Exact XY alone should not fully resolve circular lag if Q is too small.
  EXPECT_GT(exact_xy->xy_rmse, 1.0);
  // Matched-speed straight should be much better than circular baseline.
  EXPECT_LT(straight->xy_rmse, baseline->xy_rmse * 0.25);
  // Adequate sigma_accel should substantially reduce circular XY error.
  EXPECT_LT(sigma8->xy_rmse, baseline->xy_rmse * 0.5);
}

TEST(NamA2b6aGateD, MappingImpactWithDiagnosticSigmaAccel)
{
  auto cfg = make_e3();
  const auto cam = make_default_slam_payload_camera_model();
  auto noise = default_noise_from_nam_config();

  SyntheticMeasurementBundle bundle;
  ASSERT_TRUE(generate_synthetic_measurements(cfg, cam, noise, bundle));
  SharedInitialState init;
  ASSERT_TRUE(build_shared_initial_state(cfg, bundle, init));

  RunTelemetry orig_a0, orig_b, diag_a0, diag_b, diag_c;
  ASSERT_TRUE(run_estimator_experiment(
    EstimatorRole::NavOnlyStrict, cfg, bundle, init, cam, orig_a0));
  ASSERT_TRUE(run_estimator_experiment(
    EstimatorRole::MappingOnly, cfg, bundle, init, cam, orig_b));

  cfg.sigma_accel = 8.0;
  ASSERT_TRUE(run_estimator_experiment(
    EstimatorRole::NavOnlyStrict, cfg, bundle, init, cam, diag_a0));
  ASSERT_TRUE(run_estimator_experiment(
    EstimatorRole::MappingOnly, cfg, bundle, init, cam, diag_b));
  ASSERT_TRUE(run_estimator_experiment(
    EstimatorRole::FullStateVisual, cfg, bundle, init, cam, diag_c));

  EXPECT_NEAR(arma::norm(diag_a0.nav_state_final - diag_b.nav_state_final), 0.0, 1e-9);
  EXPECT_LT(diag_a0.nav_final.pos_xy_rmse, orig_a0.nav_final.pos_xy_rmse);

  std::ofstream out(std::string(kArt) + "/mapping_impact.csv", std::ios::trunc);
  out << "case,config,xy_err,z_err,att_deg,map_rmse,visual_accepted\n";
  out << "E3_orig,A0," << orig_a0.nav_final.pos_xy_rmse << ',' << orig_a0.nav_final.pos_z_rmse
      << ',' << orig_a0.nav_final.att_rmse_deg << ",0,0\n";
  out << "E3_orig,B," << orig_b.nav_final.pos_xy_rmse << ',' << orig_b.nav_final.pos_z_rmse
      << ',' << orig_b.nav_final.att_rmse_deg << ',' << orig_b.map_final.final_rmse << ','
      << orig_b.visual_accepted << '\n';
  out << "E3_diag_sa8,A0," << diag_a0.nav_final.pos_xy_rmse << ',' << diag_a0.nav_final.pos_z_rmse
      << ',' << diag_a0.nav_final.att_rmse_deg << ",0,0\n";
  out << "E3_diag_sa8,B," << diag_b.nav_final.pos_xy_rmse << ',' << diag_b.nav_final.pos_z_rmse
      << ',' << diag_b.nav_final.att_rmse_deg << ',' << diag_b.map_final.final_rmse << ','
      << diag_b.visual_accepted << '\n';
  out << "E3_diag_sa8,C," << diag_c.nav_final.pos_xy_rmse << ',' << diag_c.nav_final.pos_z_rmse
      << ',' << diag_c.nav_final.att_rmse_deg << ',' << diag_c.map_final.final_rmse << ','
      << diag_c.visual_accepted << '\n';
}

}  // namespace
