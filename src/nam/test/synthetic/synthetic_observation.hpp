#ifndef NAM_TEST_SYNTHETIC_OBSERVATION_HPP
#define NAM_TEST_SYNTHETIC_OBSERVATION_HPP

#include "camera_model.hpp"
#include "synthetic_types.hpp"

#include <vector>

namespace nam
{
namespace synthetic
{

// Independent pinhole reference (does not call production project_landmark).
bool independent_project_landmark_truth(
  const TruthNavigation & nav,
  const CameraModelConfig & camera,
  const arma::vec::fixed<3> & m_W,
  arma::vec::fixed<2> & pixel_out,
  double & depth_C_out);

struct SyntheticMeasurementBundle
{
  PrecomputedSchedule schedule;
  std::vector<AttitudeMeasurement> attitude;
  std::vector<PositionMeasurement> position_xy;
  std::vector<AltitudeMeasurement> altitude;
  std::vector<VisualMeasurement> visual;
  std::vector<LandmarkManageEvent> landmark_events;
  std::vector<GroundTruthLandmark> ground_truth_landmarks;
};

struct NoiseParameters
{
  arma::mat::fixed<3, 3> R_theta{};
  arma::mat::fixed<2, 2> R_xy{};
  double R_alt = 0.0;
  arma::mat::fixed<2, 2> R_uv{};
  double xy_sigma_scale = 1.0;
};

bool build_synthetic_schedule(
  double duration_s,
  PrecomputedSchedule & schedule_out,
  bool include_camera_epochs = true);

bool generate_synthetic_measurements(
  const ExperimentConfig & cfg,
  const CameraModelConfig & camera,
  const NoiseParameters & noise,
  SyntheticMeasurementBundle & bundle_out);

}  // namespace synthetic
}  // namespace nam

#endif