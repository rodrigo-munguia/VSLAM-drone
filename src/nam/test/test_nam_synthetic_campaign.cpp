/**
 * NAM-A2b.6 Gates B/C — bounded comparative synthetic campaign (gtest).
 */

#include <fstream>
#include <gtest/gtest.h>

#include "camera_model.hpp"
#include "landmark_index.hpp"
#include "nam_types.hpp"
#include "navigation_filter.hpp"
#include "navigation_process_noise.hpp"

#include "synthetic/synthetic_experiment.hpp"
#include "synthetic/synthetic_metrics.hpp"
#include "synthetic/synthetic_observation.hpp"
#include "synthetic/synthetic_trajectory.hpp"

using nam::AccelerationNoiseConfig;
using nam::MotionModelConfig;
using nam::NavigationState;

using nam::CameraModelConfig;
using nam::LandmarkAugmentStatus;
using nam::LandmarkId;
using nam::NavigationFilter;
using nam::make_default_slam_payload_camera_model;
using nam::synthetic::EstimatorRole;
using nam::synthetic::ExperimentConfig;
using nam::synthetic::LandmarkInitModel;
using nam::synthetic::MountingFixture;
using nam::synthetic::RunTelemetry;
using nam::synthetic::ScenarioKind;
using nam::synthetic::SharedInitialState;
using nam::synthetic::SyntheticMeasurementBundle;
using nam::synthetic::TrajectoryKind;
using nam::synthetic::build_shared_initial_state;
using nam::synthetic::default_noise_from_nam_config;
using nam::synthetic::generate_synthetic_measurements;
using nam::synthetic::run_estimator_experiment;

namespace
{

struct CampaignCase
{
  const char * label;
  TrajectoryKind traj;
  MountingFixture mount;
  ScenarioKind scenario;
  uint64_t seed;
  double duration;
  double sigma_a;
};

void append_summary_csv(
  const std::string & path,
  const CampaignCase & c,
  EstimatorRole role,
  const RunTelemetry & t)
{
  std::ofstream out(path, std::ios::app);
  out << c.label << "," << nam::synthetic::to_string(c.scenario) << ","
      << nam::synthetic::to_string(c.traj) << ","
      << nam::synthetic::to_string(c.mount) << "," << c.seed << ","
      << nam::synthetic::to_string(role) << "," << t.prediction_count << ","
      << t.nav_final.pos_xy_rmse << "," << t.nav_final.pos_z_rmse << ","
      << t.nav_final.att_rmse_deg << "," << t.map_final.final_rmse << ","
      << t.visual_accepted << "," << t.cov_final.min_eig << ","
      << t.cov_final.psd_relative_residual << "\n";
}

void run_ab_compare(const CampaignCase & c, const std::string & csv_path)
{
  ExperimentConfig cfg;
  cfg.trajectory = c.traj;
  cfg.mounting = c.mount;
  cfg.scenario = c.scenario;
  cfg.master_seed = c.seed;
  cfg.duration_s = c.duration;
  cfg.sigma_alpha = 0.05;
  cfg.sigma_accel = c.sigma_a;
  if (c.scenario == ScenarioKind::KnownAnswerS0) {
    cfg.sigma_alpha = 0.0;
    cfg.sigma_accel = 0.0;
  }
  if (c.scenario == ScenarioKind::DegradedXyS2) {
    cfg.xy_sigma_scale = 3.0;
  }
  if (c.scenario == ScenarioKind::XyOutageS3) {
    cfg.outage_start_s = 0.35 * c.duration;
    cfg.outage_end_s = 0.55 * c.duration;
  }

  const CameraModelConfig cam = make_default_slam_payload_camera_model();
  auto noise = default_noise_from_nam_config();
  noise.xy_sigma_scale = cfg.xy_sigma_scale;
  SyntheticMeasurementBundle bundle;
  ASSERT_TRUE(generate_synthetic_measurements(cfg, cam, noise, bundle));
  SharedInitialState init;
  ASSERT_TRUE(build_shared_initial_state(cfg, bundle, init));

  RunTelemetry t_a0, t_a, t_b, t_c;
  ASSERT_TRUE(run_estimator_experiment(EstimatorRole::NavOnlyStrict, cfg, bundle, init, cam, t_a0));
  ASSERT_TRUE(run_estimator_experiment(EstimatorRole::AugmentedNoVisual, cfg, bundle, init, cam, t_a))
    << t_a.failure_stage;
  ASSERT_TRUE(run_estimator_experiment(EstimatorRole::MappingOnly, cfg, bundle, init, cam, t_b));
  ASSERT_TRUE(run_estimator_experiment(EstimatorRole::FullStateVisual, cfg, bundle, init, cam, t_c));

  EXPECT_EQ(t_a0.prediction_count, t_b.prediction_count);
  EXPECT_NEAR(arma::norm(t_a0.nav_state_final - t_b.nav_state_final), 0.0, 1e-9);
  EXPECT_NEAR(arma::abs(t_a0.nav_cov_final - t_b.nav_cov_final).max(), 0.0, 1e-9);

  append_summary_csv(csv_path, c, EstimatorRole::NavOnlyStrict, t_a0);
  append_summary_csv(csv_path, c, EstimatorRole::AugmentedNoVisual, t_a);
  append_summary_csv(csv_path, c, EstimatorRole::MappingOnly, t_b);
  append_summary_csv(csv_path, c, EstimatorRole::FullStateVisual, t_c);
}

TEST(NamA2b6Campaign, BoundedExperimentalMatrix)
{
  const std::string csv =
    "/home/rmung/DEV/projects/EKF-MonoSLAM-Range-To-Base/docs/nam-a2b6/artifacts/campaign_summary.csv";
  {
    std::ofstream hdr(csv, std::ios::trunc);
    hdr << "experiment,scenario,trajectory,mount,seed,config,predict_count,"
           "xy_rmse,z_rmse,att_rmse_deg,map_rmse,visual_accepted,min_eig,psd_rel\n";
  }
  const CampaignCase cases[] = {
    {"E0", TrajectoryKind::StraightTranslation, MountingFixture::McRigid,
      ScenarioKind::KnownAnswerS0, 1, 4.0, 0.0},
    {"E1", TrajectoryKind::StraightTranslation, MountingFixture::McRigid,
      ScenarioKind::NominalNoisyS1, 11, 8.0, 0.25},
    {"E2", TrajectoryKind::RoundedRectangle, MountingFixture::McStabilized,
      ScenarioKind::NominalNoisyS1, 12, 10.0, 0.25},
    {"E3", TrajectoryKind::SmoothCircular, MountingFixture::FwRigid,
      ScenarioKind::NominalNoisyS1, 13, 10.0, 0.35},
    {"E4", TrajectoryKind::SmoothCircular, MountingFixture::FwStabilized,
      ScenarioKind::DegradedXyS2, 14, 10.0, 0.35},
    {"E5", TrajectoryKind::RoundedRectangle, MountingFixture::FwRigid,
      ScenarioKind::XyOutageS3, 15, 12.0, 0.3},
    {"E6", TrajectoryKind::StraightTranslation, MountingFixture::McStabilized,
      ScenarioKind::DynamicLandmarksS4, 16, 8.0, 0.2},
  };
  for (const auto & c : cases) {
    SCOPED_TRACE(c.label);
    run_ab_compare(c, csv);
  }
}

TEST(NamA2b6GateC, Representative100LandmarkIntegration)
{
  NavigationFilter f(MotionModelConfig{}, AccelerationNoiseConfig{}, 100);
  NavigationState nav;
  nav.set_position_world(arma::vec::fixed<3>({0.0, 0.0, 15.0}));
  ASSERT_TRUE(f.initialize(nav, 0.1 * arma::eye(13, 13)));
  const arma::mat R = arma::eye(3, 3);
  for (int i = 0; i < 100; ++i) {
    const LandmarkId id = static_cast<LandmarkId>(2000 + i);
    const arma::vec::fixed<3> m({static_cast<double>(i % 10), static_cast<double>(i / 10), 0.0});
    arma::mat C = arma::zeros(f.augmented_state().n_elem, 3);
    C.submat(7, 0, 9, 2) = 0.01 * arma::eye(3, 3);
    ASSERT_EQ(f.augment_landmark(id, m, C, R).status, LandmarkAugmentStatus::Accepted);
    if (i % 11 == 0) {
      ASSERT_TRUE(f.predict(0.02));
    }
  }
  EXPECT_EQ(f.landmark_count(), 100u);
  const auto d = nam::synthetic::diagnose_covariance(f.augmented_covariance());
  EXPECT_GE(d.min_eig, -1e-7);
  EXPECT_LE(d.psd_relative_residual, 1e-5);
}

TEST(NamA2b6Reproducibility, MatchedSeedProducesIdenticalTelemetry)
{
  ExperimentConfig cfg;
  cfg.scenario = ScenarioKind::NominalNoisyS1;
  cfg.trajectory = TrajectoryKind::StraightTranslation;
  cfg.master_seed = 99;
  cfg.duration_s = 3.0;
  cfg.sigma_accel = 0.2;
  const CameraModelConfig cam = make_default_slam_payload_camera_model();
  const auto noise = default_noise_from_nam_config();
  SyntheticMeasurementBundle bundle;
  ASSERT_TRUE(generate_synthetic_measurements(cfg, cam, noise, bundle));
  SharedInitialState init;
  ASSERT_TRUE(build_shared_initial_state(cfg, bundle, init));
  RunTelemetry a, b;
  ASSERT_TRUE(run_estimator_experiment(EstimatorRole::MappingOnly, cfg, bundle, init, cam, a));
  ASSERT_TRUE(run_estimator_experiment(EstimatorRole::MappingOnly, cfg, bundle, init, cam, b));
  EXPECT_EQ(a.prediction_count, b.prediction_count);
  EXPECT_NEAR(arma::norm(a.nav_state_final - b.nav_state_final), 0.0, 0.0);
  EXPECT_NEAR(arma::abs(a.nav_cov_final - b.nav_cov_final).max(), 0.0, 0.0);
  EXPECT_DOUBLE_EQ(a.map_final.final_rmse, b.map_final.final_rmse);
}

}  // namespace