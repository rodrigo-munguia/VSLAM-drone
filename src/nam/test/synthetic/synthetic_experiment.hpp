#ifndef NAM_TEST_SYNTHETIC_EXPERIMENT_HPP
#define NAM_TEST_SYNTHETIC_EXPERIMENT_HPP

#include "synthetic_metrics.hpp"
#include "synthetic_observation.hpp"
#include "synthetic_types.hpp"

#include <string>

namespace nam
{
namespace synthetic
{

struct SharedInitialState
{
  NavigationState navigation;
  arma::mat navigation_covariance;
  struct LandmarkPrior
  {
    LandmarkId id = 0;
    arma::vec::fixed<3> mean{};
    arma::mat covariance;  // 3x3
    arma::mat cross_covariance;  // D×3 at augment time (empty → zeros)
  };
  std::vector<LandmarkPrior> landmarks;
  std::vector<GroundTruthLandmark> landmark_initial_estimates;
};

struct RunTelemetry
{
  int prediction_count = 0;
  int visual_accepted = 0;
  int visual_rejected = 0;
  NavigationAccuracySummary nav_final;
  MapAccuracySummary map_final;
  CovarianceDiagnostic cov_final;
  arma::vec nav_state_final;
  arma::mat nav_cov_final;
  std::string failure_stage;
};

NoiseParameters default_noise_from_nam_config();

bool build_shared_initial_state(
  const ExperimentConfig & cfg,
  const SyntheticMeasurementBundle & bundle,
  SharedInitialState & init_out);

bool run_estimator_experiment(
  EstimatorRole role,
  const ExperimentConfig & cfg,
  const SyntheticMeasurementBundle & bundle,
  const SharedInitialState & init,
  const CameraModelConfig & camera,
  RunTelemetry & telemetry_out);

}  // namespace synthetic
}  // namespace nam

#endif