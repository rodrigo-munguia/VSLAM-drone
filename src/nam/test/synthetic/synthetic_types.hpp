#ifndef NAM_TEST_SYNTHETIC_TYPES_HPP
#define NAM_TEST_SYNTHETIC_TYPES_HPP

// Shared types for NAM-A2b.6 synthetic validation (test-only).

#include "landmark_index.hpp"
#include "nam_types.hpp"

#include <cstdint>
#include <string>
#include <vector>

namespace nam
{
namespace synthetic
{

enum class EstimatorRole
{
  NavOnlyStrict = 0,   // A0: no landmarks, no visual
  AugmentedNoVisual = 1,  // A
  MappingOnly = 2,     // B
  FullStateVisual = 3  // C
};

enum class TrajectoryKind
{
  StraightTranslation = 0,
  RoundedRectangle = 1,
  SmoothCircular = 2
};

enum class MountingFixture
{
  McRigid = 0,
  McStabilized = 1,
  FwRigid = 2,
  FwStabilized = 3
};

enum class ScenarioKind
{
  KnownAnswerS0 = 0,
  NominalNoisyS1 = 1,
  DegradedXyS2 = 2,
  XyOutageS3 = 3,
  DynamicLandmarksS4 = 4
};

enum class LandmarkInitModel
{
  IndependentPrior = 0,
  NavigationDependent = 1
};

struct TruthNavigation
{
  arma::vec::fixed<4> q_WA{};
  arma::vec::fixed<3> omega_A{};
  arma::vec::fixed<3> p_WA{};
  arma::vec::fixed<3> v_WA{};
};

struct GroundTruthLandmark
{
  LandmarkId id = 0;
  arma::vec::fixed<3> m_W{};
};

struct AttitudeMeasurement
{
  double time_s = 0.0;
  arma::vec::fixed<4> q_meas{};
  arma::mat::fixed<3, 3> R_theta{};
};

struct PositionMeasurement
{
  double time_s = 0.0;
  arma::vec::fixed<2> z_xy{};
  arma::mat::fixed<2, 2> R_xy{};
  bool enabled = true;
};

struct AltitudeMeasurement
{
  double time_s = 0.0;
  double altitude = 0.0;
  double variance = 0.0;
  bool enabled = true;
};

struct VisualMeasurement
{
  double time_s = 0.0;
  LandmarkId landmark_id = 0;
  arma::vec::fixed<2> pixel{};
  arma::mat::fixed<2, 2> R_uv{};
  bool held_out = false;
};

struct LandmarkManageEvent
{
  enum class Op { Augment, Remove, RemoveBatch };
  double time_s = 0.0;
  Op op = Op::Augment;
  LandmarkId id = 0;
  std::vector<LandmarkId> batch_ids;
  arma::vec::fixed<3> initial_position{};
  arma::mat initial_covariance;  // 3x3 or from model
  LandmarkInitModel init_model = LandmarkInitModel::IndependentPrior;
};

struct PrecomputedSchedule
{
  double t_start_s = 0.0;
  double t_end_s = 0.0;
  std::vector<double> epoch_times_s;  // strictly increasing, includes start
  std::string schedule_id;
};

struct ExperimentConfig
{
  TrajectoryKind trajectory = TrajectoryKind::StraightTranslation;
  MountingFixture mounting = MountingFixture::McRigid;
  ScenarioKind scenario = ScenarioKind::KnownAnswerS0;
  LandmarkInitModel landmark_init = LandmarkInitModel::IndependentPrior;
  uint64_t master_seed = 1;
  double duration_s = 5.0;
  double sigma_accel = 0.0;
  double sigma_alpha = 0.0;
  double lambda_v = 0.0;
  double lambda_omega = 0.0;
  double xy_sigma_scale = 1.0;
  double outage_start_s = -1.0;
  double outage_end_s = -1.0;
  int initial_landmark_count = 8;
  int max_landmarks = 100;
  bool visual_gating = false;
  // Optional trajectory kinematics overrides (<0 → built-in defaults).
  double traj_speed_m_s = -1.0;
  double traj_radius_m = -1.0;
  bool traj_include_hover = false;
  // Include camera-rate epochs in prediction schedule without visual updates.
  bool include_camera_prediction_epochs = true;
};

const char * to_string(TrajectoryKind k);
const char * to_string(MountingFixture m);
const char * to_string(ScenarioKind s);
const char * to_string(EstimatorRole r);

}  // namespace synthetic
}  // namespace nam

#endif