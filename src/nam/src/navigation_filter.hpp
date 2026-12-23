#ifndef NAM_NAVIGATION_FILTER_HPP
#define NAM_NAVIGATION_FILTER_HPP

// Augmented-state owning EKF (NAM-A2b.1 ownership, A2b.2 prediction/correction).
//
// Prediction: static landmarks; structured P_RR, P_RM, P_MM blocks (F, Q at prior).
// External nav correction: H = [H_R, 0]; low-rank Joseph-equiv. + quat normalize.

#include "camera_model.hpp"
#include "joint_visual_correction.hpp"
#include "landmark_augmentation.hpp"
#include "landmark_index.hpp"
#include "landmark_initialization.hpp"
#include "nam_types.hpp"
#include "navigation_measurements.hpp"
#include "navigation_model.hpp"
#include "navigation_process_noise.hpp"
#include "visual_correction.hpp"

#include <armadillo>
#include <cstddef>
#include <optional>
#include <vector>

namespace nam
{

class NavigationFilterTestSupport;

constexpr double kCovSymmetryTol = 1e-10;
constexpr double kCovPsdTol = 1e-10;
constexpr double kMeasCovPdTol = 1e-12;

class NavigationFilter
{
public:
  NavigationFilter(
    const MotionModelConfig & motion_config = MotionModelConfig{},
    const AccelerationNoiseConfig & noise_config = AccelerationNoiseConfig{},
    std::size_t max_landmarks = static_cast<std::size_t>(kDefaultMaxLandmarks),
    const VisualCorrectionConfig & visual_config = VisualCorrectionConfig{});

  bool initialize(
    const NavigationState & state,
    const arma::mat & covariance);

  bool predict(double dt);

  // Read-only prediction of augmented estimate (does not mutate filter).
  bool predict_temporary(
    double dt, arma::vec & x_out, arma::mat & P_out) const;

  MeasurementUpdateResult update_position_xy(
    const arma::vec::fixed<2> & z_xy,
    const arma::mat::fixed<2, 2> & R_xy,
    const InnovationGatingConfig & gating = InnovationGatingConfig{});

  MeasurementUpdateResult update_position_xyz(
    const arma::vec::fixed<3> & z_xyz,
    const arma::mat::fixed<3, 3> & R_xyz,
    const InnovationGatingConfig & gating = InnovationGatingConfig{});

  MeasurementUpdateResult update_altitude(
    double altitude,
    double altitude_variance,
    const InnovationGatingConfig & gating = InnovationGatingConfig{});

  MeasurementUpdateResult update_velocity_world(
    const arma::vec::fixed<3> & velocity,
    const arma::mat::fixed<3, 3> & R_v,
    const InnovationGatingConfig & gating = InnovationGatingConfig{});

  MeasurementUpdateResult update_attitude(
    const arma::vec::fixed<4> & measured_quaternion_WB,
    const arma::mat::fixed<3, 3> & angular_covariance,
    const InnovationGatingConfig & gating = InnovationGatingConfig{});

  // Associated Cartesian landmark observation (NAM-A2b.5). Caller supplies
  // identity and pixel; no feature association. Mode from construction config.
  // Optional R_uv / gating overrides: empty optional → configured defaults.
  VisualMeasurementUpdateResult update_landmark_observation(
    LandmarkId landmark_id,
    const arma::vec::fixed<2> & observed_pixel,
    const CameraModelConfig & camera_model,
    const std::optional<arma::mat::fixed<2, 2>> & pixel_covariance = std::nullopt,
    const std::optional<InnovationGatingConfig> & gating = std::nullopt);

  // Joint multi-landmark visual correction at a common prior (NAM-A3.8).
  // blocks must already be gated/admitted; empty → InvalidInput.
  MeasurementUpdateStatus apply_joint_visual_update(
    const std::vector<JointVisualObservationBlock> & blocks,
    double * joint_nis_out = nullptr);

  LandmarkAugmentResult augment_landmark(
    LandmarkId landmark_id,
    const arma::vec::fixed<3> & landmark_position,
    const arma::mat & cross_covariance,
    const arma::mat & landmark_covariance);

  LandmarkAugmentResult augment_landmark_from_navigation(
    LandmarkId landmark_id,
    const arma::vec::fixed<3> & landmark_position,
    const arma::mat & J_navigation,
    const arma::mat & conditional_covariance);

  // Grouped nav-dependent births (NAM-A4). Atomic: all or none.
  LandmarkAugmentResult augment_landmarks_grouped(
    const std::vector<GroupedLandmarkBirth> & births,
    bool fast_construction_psd_checks = true);

  LandmarkRemoveResult remove_landmark(LandmarkId landmark_id);

  LandmarkRemoveResult remove_landmarks(const std::vector<LandmarkId> & landmark_ids);

  std::size_t max_landmarks() const { return max_landmarks_; }

  bool is_initialized() const { return initialized_; }

  // Navigation-only views (13-D). Values are extracted from authoritative storage.
  NavigationState state() const;

  arma::mat covariance() const;

  std::size_t landmark_count() const { return landmark_slots_.size(); }

  const arma::vec & augmented_state() const { return x_; }

  const arma::mat & augmented_covariance() const { return P_; }

  const std::vector<LandmarkSlot> & landmark_slots() const { return landmark_slots_; }

  std::optional<std::size_t> landmark_slot_index(LandmarkId id) const;

  std::optional<arma::vec::fixed<3>> landmark_position(LandmarkId id) const;

  std::optional<std::size_t> landmark_state_index(LandmarkId id) const;

  const MotionModelConfig & motion_config() const { return motion_config_; }

  const AccelerationNoiseConfig & noise_config() const { return noise_config_; }

  const VisualCorrectionConfig & visual_config() const { return visual_config_; }

  VisualUpdateMode visual_update_mode() const { return visual_config_.mode(); }

private:
  friend class NavigationFilterTestSupport;

  bool assign_validated_estimate_for_test(
    arma::vec x,
    arma::mat P,
    std::vector<LandmarkSlot> slots);

  NavigationState navigation_state_prior() const;

  MeasurementUpdateResult apply_measurement_correction(
    const arma::vec & innovation,
    const arma::mat & H,
    const arma::mat & R,
    const InnovationGatingConfig & gating);

  arma::vec x_;
  arma::mat P_;
  std::vector<LandmarkSlot> landmark_slots_;
  MotionModelConfig motion_config_;
  AccelerationNoiseConfig noise_config_;
  VisualCorrectionConfig visual_config_;
  std::size_t max_landmarks_;
  bool initialized_;
};

}  // namespace nam

#endif  // NAM_NAVIGATION_FILTER_HPP