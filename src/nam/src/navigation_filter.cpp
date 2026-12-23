#include "navigation_filter.hpp"

#include "camera_time_prior.hpp"
#include "augmented_prediction.hpp"
#include "augmented_state_layout.hpp"
#include "covariance_math.hpp"
#include "landmark_augmentation.hpp"
#include "measurement_correction.hpp"
#include "navigation_jacobians.hpp"
#include "navigation_model.hpp"
#include "visual_correction.hpp"
#include "visual_jacobians.hpp"
#include "visual_measurements.hpp"

#include <cmath>

namespace nam
{
namespace
{

bool covariance_is_symmetric(const arma::mat & M, double tol)
{
  const double scale = std::max(1.0, arma::abs(M).max());
  return arma::abs(M - M.t()).max() <= tol * scale;
}

bool covariance_is_psd(const arma::mat & P, double tol)
{
  const arma::mat Ps = 0.5 * (P + P.t());
  arma::vec eigval;
  if (!arma::eig_sym(eigval, Ps)) {
    return false;
  }
  const double scale = std::max(1.0, arma::abs(eigval).max());
  return eigval.min() >= -tol * scale;
}

bool measurement_covariance_is_pd(const arma::mat & R, double tol)
{
  if (!covariance_is_symmetric(R, kCovSymmetryTol)) {
    return false;
  }
  arma::mat Rchol;
  if (arma::chol(Rchol, 0.5 * (R + R.t()), "lower")) {
    return true;
  }
  arma::vec eigval;
  if (!arma::eig_sym(eigval, 0.5 * (R + R.t()))) {
    return false;
  }
  return eigval.min() > tol;
}

MeasurementUpdateResult make_status(MeasurementUpdateStatus status)
{
  MeasurementUpdateResult r;
  r.status = status;
  return r;
}

}  // namespace

NavigationFilter::NavigationFilter(
  const MotionModelConfig & motion_config,
  const AccelerationNoiseConfig & noise_config,
  std::size_t max_landmarks,
  const VisualCorrectionConfig & visual_config)
: x_(kNavStateDim, arma::fill::zeros),
  P_(kNavStateDim, kNavStateDim, arma::fill::zeros),
  landmark_slots_(),
  motion_config_(motion_config),
  noise_config_(noise_config),
  visual_config_(visual_config),
  max_landmarks_(max_landmarks),
  initialized_(false)
{
  x_(0) = 1.0;
  if (!visual_config_.is_valid()) {
    // Fall back to shipped mapping-only defaults (constructor contracts assume
    // callers validate NamConfig; keep filter constructible for tests).
    visual_config_ = VisualCorrectionConfig{};
  }
}

NavigationState NavigationFilter::state() const
{
  return navigation_prefix(x_);
}

arma::mat NavigationFilter::covariance() const
{
  if (static_cast<int>(P_.n_rows) < kNavStateDim ||
      static_cast<int>(P_.n_cols) < kNavStateDim) {
    return arma::mat(kNavStateDim, kNavStateDim, arma::fill::zeros);
  }
  return P_.submat(0, 0, kNavStateDim - 1, kNavStateDim - 1);
}

NavigationState NavigationFilter::navigation_state_prior() const
{
  return navigation_prefix(x_);
}

std::optional<std::size_t> NavigationFilter::landmark_slot_index(LandmarkId id) const
{
  for (std::size_t i = 0; i < landmark_slots_.size(); ++i) {
    if (landmark_slots_[i].id == id) {
      return i;
    }
  }
  return std::nullopt;
}

std::optional<arma::vec::fixed<3>> NavigationFilter::landmark_position(LandmarkId id) const
{
  const auto slot = landmark_slot_index(id);
  if (!slot) {
    return std::nullopt;
  }
  const std::size_t i0 = landmark_state_index0(*slot);
  if (i0 + 2 >= static_cast<std::size_t>(x_.n_elem)) {
    return std::nullopt;
  }
  arma::vec::fixed<3> p;
  p = x_.subvec(static_cast<arma::uword>(i0),
    static_cast<arma::uword>(i0 + kLandmarkDim - 1));
  return p;
}

std::optional<std::size_t> NavigationFilter::landmark_state_index(LandmarkId id) const
{
  const auto slot = landmark_slot_index(id);
  if (!slot) {
    return std::nullopt;
  }
  return landmark_state_index0(*slot);
}

bool NavigationFilter::assign_validated_estimate_for_test(
  arma::vec x,
  arma::mat P,
  std::vector<LandmarkSlot> slots)
{
  if (!validate_augmented_estimate_candidate(x, P, slots)) {
    return false;
  }

  arma::vec x_out = x;
  arma::mat P_out = P;
  if (!normalize_quaternion_state_covariance(x_out, P_out)) {
    return false;
  }
  if (!validate_augmented_estimate_candidate(x_out, P_out, slots)) {
    return false;
  }

  x_ = std::move(x_out);
  P_ = std::move(P_out);
  landmark_slots_ = std::move(slots);
  initialized_ = true;
  return true;
}

bool NavigationFilter::initialize(
  const NavigationState & state,
  const arma::mat & covariance)
{
  if (!motion_config_.is_valid() || !noise_config_.is_valid()) {
    return false;
  }
  if (!state.has_exact_nav_dimension() || !state.is_finite() ||
      !state.quaternion_norm_ok()) {
    return false;
  }
  if (static_cast<int>(covariance.n_rows) != kNavStateDim ||
      static_cast<int>(covariance.n_cols) != kNavStateDim) {
    return false;
  }
  if (!is_finite_mat(covariance)) {
    return false;
  }

  if (!covariance_is_symmetric(covariance, kCovSymmetryTol)) {
    return false;
  }
  if (!covariance_is_psd(covariance, kCovPsdTol)) {
    return false;
  }

  arma::vec x = state.x;
  arma::mat P = covariance;
  if (!normalize_quaternion_state_covariance(x, P)) {
    return false;
  }

  if (!is_finite_vec(x) || !is_finite_mat(P)) {
    return false;
  }
  if (std::abs(arma::norm(x.subvec(0, 3)) - 1.0) > kUnitQuatTol) {
    return false;
  }

  x_ = std::move(x);
  P_ = std::move(P);
  landmark_slots_.clear();
  initialized_ = true;
  return true;
}

bool NavigationFilter::predict_temporary(
  double dt, arma::vec & x_out, arma::mat & P_out) const
{
  if (!initialized_) {
    return false;
  }
  return predict_augmented_estimate(
    x_, P_, dt, motion_config_, noise_config_, x_out, P_out);
}

bool NavigationFilter::predict(double dt)
{
  if (!initialized_) {
    return false;
  }
  if (!std::isfinite(dt) || dt < 0.0) {
    return false;
  }
  if (!motion_config_.is_valid() || !noise_config_.is_valid()) {
    return false;
  }

  if (dt == 0.0) {
    return true;
  }

  arma::vec x_new;
  arma::mat P_new;
  if (!predict_augmented_estimate(
        x_, P_, dt, motion_config_, noise_config_, x_new, P_new))
  {
    return false;
  }

  x_ = std::move(x_new);
  P_ = std::move(P_new);
  return true;
}

MeasurementUpdateResult NavigationFilter::apply_measurement_correction(
  const arma::vec & innovation,
  const arma::mat & H,
  const arma::mat & R,
  const InnovationGatingConfig & gating)
{
  if (!initialized_) {
    return make_status(MeasurementUpdateStatus::InvalidInput);
  }

  LinearMeasurementCorrectionConfig cfg;
  cfg.gating = gating;
  cfg.meas_cov_pd_tol = kMeasCovPdTol;
  cfg.cov_symmetry_tol = kCovSymmetryTol;

  arma::vec x_out;
  arma::mat P_out;
  const MeasurementUpdateResult result = apply_nav_prefix_measurement_correction(
    x_, P_, innovation, H, R, cfg, x_out, P_out);

  if (result.status == MeasurementUpdateStatus::Accepted) {
    x_ = std::move(x_out);
    P_ = std::move(P_out);
  }
  return result;
}

MeasurementUpdateResult NavigationFilter::update_position_xy(
  const arma::vec::fixed<2> & z_xy,
  const arma::mat::fixed<2, 2> & R_xy,
  const InnovationGatingConfig & gating)
{
  if (!initialized_) {
    return make_status(MeasurementUpdateStatus::InvalidInput);
  }
  if (!is_finite_vec(z_xy) || !is_finite_mat(R_xy)) {
    return make_status(MeasurementUpdateStatus::InvalidInput);
  }

  const NavigationState nav = navigation_state_prior();
  const arma::vec::fixed<2> h = predicted_position_xy(nav);
  const arma::vec innovation = z_xy - h;
  const arma::mat H = position_xy_jacobian();
  return apply_measurement_correction(innovation, H, arma::mat(R_xy), gating);
}

MeasurementUpdateResult NavigationFilter::update_position_xyz(
  const arma::vec::fixed<3> & z_xyz,
  const arma::mat::fixed<3, 3> & R_xyz,
  const InnovationGatingConfig & gating)
{
  if (!initialized_) {
    return make_status(MeasurementUpdateStatus::InvalidInput);
  }
  if (!is_finite_vec(z_xyz) || !is_finite_mat(R_xyz)) {
    return make_status(MeasurementUpdateStatus::InvalidInput);
  }

  const NavigationState nav = navigation_state_prior();
  const arma::vec::fixed<3> h = predicted_position_xyz(nav);
  const arma::vec innovation = z_xyz - h;
  const arma::mat H = position_xyz_jacobian();
  return apply_measurement_correction(innovation, H, arma::mat(R_xyz), gating);
}

MeasurementUpdateResult NavigationFilter::update_altitude(
  double altitude,
  double altitude_variance,
  const InnovationGatingConfig & gating)
{
  if (!initialized_) {
    return make_status(MeasurementUpdateStatus::InvalidInput);
  }
  if (!std::isfinite(altitude) || !std::isfinite(altitude_variance) ||
      !(altitude_variance > 0.0)) {
    return make_status(MeasurementUpdateStatus::InvalidInput);
  }

  arma::mat R(1, 1);
  R(0, 0) = altitude_variance;

  const NavigationState nav = navigation_state_prior();
  const double h = predicted_altitude(nav);
  arma::vec innovation(1);
  innovation(0) = altitude - h;
  const arma::mat H = altitude_jacobian();
  return apply_measurement_correction(innovation, H, R, gating);
}

MeasurementUpdateResult NavigationFilter::update_velocity_world(
  const arma::vec::fixed<3> & velocity,
  const arma::mat::fixed<3, 3> & R_v,
  const InnovationGatingConfig & gating)
{
  if (!initialized_) {
    return make_status(MeasurementUpdateStatus::InvalidInput);
  }
  if (!is_finite_vec(velocity) || !is_finite_mat(R_v)) {
    return make_status(MeasurementUpdateStatus::InvalidInput);
  }

  const NavigationState nav = navigation_state_prior();
  const arma::vec::fixed<3> h = predicted_velocity_world(nav);
  const arma::vec innovation = velocity - h;
  const arma::mat H = velocity_world_jacobian();
  return apply_measurement_correction(innovation, H, arma::mat(R_v), gating);
}

MeasurementUpdateResult NavigationFilter::update_attitude(
  const arma::vec::fixed<4> & measured_quaternion_WB,
  const arma::mat::fixed<3, 3> & angular_covariance,
  const InnovationGatingConfig & gating)
{
  if (!initialized_) {
    return make_status(MeasurementUpdateStatus::InvalidInput);
  }
  if (!is_finite_vec(measured_quaternion_WB) ||
      !is_finite_mat(angular_covariance)) {
    return make_status(MeasurementUpdateStatus::InvalidInput);
  }
  if (!measurement_covariance_is_pd(arma::mat(angular_covariance), kMeasCovPdTol)) {
    return make_status(MeasurementUpdateStatus::InvalidInput);
  }

  const NavigationState nav = navigation_state_prior();
  const arma::vec::fixed<4> q_ref = nav.quaternion();

  arma::vec::fixed<4> q_aligned;
  if (!prepare_aligned_attitude_measurement(
        measured_quaternion_WB, q_ref, q_aligned)) {
    return make_status(MeasurementUpdateStatus::InvalidInput);
  }

  arma::mat::fixed<3, 3> R_obs;
  if (!transform_attitude_observation_covariance(
        q_ref, q_aligned, angular_covariance, R_obs)) {
    return make_status(MeasurementUpdateStatus::InvalidInput);
  }
  if (!measurement_covariance_is_pd(arma::mat(R_obs), kMeasCovPdTol)) {
    return make_status(MeasurementUpdateStatus::InvalidInput);
  }

  arma::vec::fixed<3> h;
  if (!predicted_attitude_observation(nav, q_ref, h)) {
    return make_status(MeasurementUpdateStatus::NumericalFailure);
  }
  const arma::vec::fixed<3> z =
    relative_quaternion_observation(q_ref, q_aligned);
  const arma::vec innovation = z - h;

  arma::mat H;
  if (!attitude_observation_jacobian(nav, q_ref, H)) {
    return make_status(MeasurementUpdateStatus::NumericalFailure);
  }

  return apply_measurement_correction(
    innovation, H, arma::mat(R_obs), gating);
}

VisualMeasurementUpdateResult NavigationFilter::update_landmark_observation(
  LandmarkId landmark_id,
  const arma::vec::fixed<2> & observed_pixel,
  const CameraModelConfig & camera_model,
  const std::optional<arma::mat::fixed<2, 2>> & pixel_covariance,
  const std::optional<InnovationGatingConfig> & gating)
{
  VisualMeasurementUpdateResult out;
  auto fail = [&](MeasurementUpdateStatus st) {
    out.status = st;
    return out;
  };

  if (!initialized_) {
    return fail(MeasurementUpdateStatus::InvalidInput);
  }
  if (!visual_config_.is_valid() || !validate_camera_model(camera_model)) {
    return fail(MeasurementUpdateStatus::InvalidInput);
  }
  if (!is_finite_vec(observed_pixel)) {
    return fail(MeasurementUpdateStatus::InvalidInput);
  }
  // Observed pixel must lie in the supported image domain [0, W-1] × [0, H-1].
  const auto & Kcam = camera_model.intrinsics;
  if (observed_pixel(0) < 0.0 || observed_pixel(1) < 0.0 ||
      observed_pixel(0) > static_cast<double>(Kcam.width - 1) ||
      observed_pixel(1) > static_cast<double>(Kcam.height - 1)) {
    return fail(MeasurementUpdateStatus::InvalidInput);
  }

  const auto slot = landmark_slot_index(landmark_id);
  const auto i0_opt = landmark_state_index(landmark_id);
  const auto m_opt = landmark_position(landmark_id);
  if (!slot.has_value() || !i0_opt.has_value() || !m_opt.has_value()) {
    return fail(MeasurementUpdateStatus::InvalidInput);
  }
  const std::size_t i0 = *i0_opt;
  const arma::vec::fixed<3> m_W = *m_opt;

  arma::mat R_uv;
  if (pixel_covariance.has_value()) {
    R_uv = arma::mat(*pixel_covariance);
  } else {
    R_uv = arma::mat(visual_config_.default_R_uv());
  }
  if (!measurement_covariance_is_pd(R_uv, kMeasCovPdTol)) {
    return fail(MeasurementUpdateStatus::InvalidInput);
  }

  InnovationGatingConfig gate_cfg =
    gating.has_value() ? *gating : visual_config_.gating;
  if (!gate_cfg.is_valid()) {
    return fail(MeasurementUpdateStatus::InvalidInput);
  }

  const NavigationState nav = navigation_state_prior();
  LandmarkProjectionJacobians jac;
  if (!compute_landmark_projection_jacobians(nav, m_W, camera_model, jac)) {
    out.projection_status = jac.status;
    return fail(MeasurementUpdateStatus::InvalidInput);
  }
  // Admission: geometrically valid prediction required; outside-image ok.
  if (!projection_is_geometrically_valid(jac.status)) {
    out.projection_status = jac.status;
    return fail(MeasurementUpdateStatus::InvalidInput);
  }
  out.predicted_pixel = jac.pixel;
  out.projection_status = jac.status;

  const arma::vec innovation = observed_pixel - jac.pixel;
  if (!is_finite_vec(innovation)) {
    return fail(MeasurementUpdateStatus::InvalidInput);
  }

  arma::mat C;
  if (!compute_visual_state_measurement_cross_covariance(
        P_, jac.H_R, jac.H_m, i0, C)) {
    return fail(MeasurementUpdateStatus::NumericalFailure);
  }
  arma::mat S;
  if (!compute_visual_innovation_covariance(
        C, jac.H_R, jac.H_m, i0, R_uv, S)) {
    return fail(MeasurementUpdateStatus::NumericalFailure);
  }
  if (!measurement_covariance_is_pd(S, kMeasCovPdTol)) {
    return fail(MeasurementUpdateStatus::NumericalFailure);
  }

  arma::mat K;
  if (!solve_visual_kalman_gain(C, S, K)) {
    return fail(MeasurementUpdateStatus::NumericalFailure);
  }
  apply_visual_gain_policy(visual_config_.mode(), K);

  VisualCorrectionMathConfig math_cfg;
  math_cfg.gating = gate_cfg;
  math_cfg.meas_cov_pd_tol = kMeasCovPdTol;
  math_cfg.cov_symmetry_tol = kCovSymmetryTol;

  arma::vec x_out;
  arma::mat P_out;
  const MeasurementUpdateResult mur = apply_visual_low_rank_correction(
    x_, P_, innovation, C, S, K, visual_config_.mode(), math_cfg, x_out, P_out);

  out.status = mur.status;
  out.innovation = mur.innovation;
  out.nis = mur.nis;
  if (mur.status == MeasurementUpdateStatus::Accepted) {
    x_ = std::move(x_out);
    P_ = std::move(P_out);
  }
  return out;
}

MeasurementUpdateStatus NavigationFilter::apply_joint_visual_update(
  const std::vector<JointVisualObservationBlock> & blocks,
  double * joint_nis_out)
{
  if (!initialized_ || blocks.empty() || !visual_config_.is_valid()) {
    return MeasurementUpdateStatus::InvalidInput;
  }

  arma::mat C;
  if (!compute_joint_visual_cross_covariance(P_, blocks, C)) {
    return MeasurementUpdateStatus::NumericalFailure;
  }
  arma::mat S;
  if (!compute_joint_visual_innovation_covariance(C, blocks, S)) {
    return MeasurementUpdateStatus::NumericalFailure;
  }

  VisualCorrectionMathConfig math_cfg;
  math_cfg.gating = visual_config_.gating;
  math_cfg.meas_cov_pd_tol = kMeasCovPdTol;
  math_cfg.cov_symmetry_tol = kCovSymmetryTol;

  // Atomic: mutate copies, commit only on success.
  arma::vec x_try = x_;
  arma::mat P_try = P_;
  const MeasurementUpdateStatus st = apply_joint_visual_correction(
    x_try, P_try, blocks, C, S, visual_config_.mode(), math_cfg, joint_nis_out);
  if (st == MeasurementUpdateStatus::Accepted) {
    x_ = std::move(x_try);
    P_ = std::move(P_try);
  }
  return st;
}

LandmarkAugmentResult NavigationFilter::augment_landmark(
  LandmarkId landmark_id,
  const arma::vec::fixed<3> & landmark_position,
  const arma::mat & cross_covariance,
  const arma::mat & landmark_covariance)
{
  arma::vec x_candidate;
  arma::mat P_candidate;
  std::vector<LandmarkSlot> slots_candidate;
  const LandmarkAugmentResult result = try_commit_landmark_augmentation(
    initialized_,
    max_landmarks_,
    x_,
    P_,
    landmark_slots_,
    landmark_id,
    landmark_position,
    cross_covariance,
    landmark_covariance,
    x_candidate,
    P_candidate,
    slots_candidate);
  if (result.status != LandmarkAugmentStatus::Accepted) {
    return result;
  }
  x_ = std::move(x_candidate);
  P_ = std::move(P_candidate);
  landmark_slots_ = std::move(slots_candidate);
  return result;
}

LandmarkAugmentResult NavigationFilter::augment_landmark_from_navigation(
  LandmarkId landmark_id,
  const arma::vec::fixed<3> & landmark_position,
  const arma::mat & J_navigation,
  const arma::mat & conditional_covariance)
{
  arma::mat C;
  arma::mat P_new;
  if (!build_navigation_dependent_landmark_covariance(
        P_, J_navigation, conditional_covariance, C, P_new)) {
    LandmarkAugmentResult r;
    r.status = LandmarkAugmentStatus::InvalidInput;
    return r;
  }
  return augment_landmark(landmark_id, landmark_position, C, P_new);
}

LandmarkAugmentResult NavigationFilter::augment_landmarks_grouped(
  const std::vector<GroupedLandmarkBirth> & births,
  bool fast_construction_psd_checks)
{
  arma::vec x_candidate;
  arma::mat P_candidate;
  std::vector<LandmarkSlot> slots_candidate;
  const LandmarkAugmentResult result = try_commit_grouped_landmark_augmentation(
    initialized_,
    max_landmarks_,
    x_,
    P_,
    landmark_slots_,
    births,
    fast_construction_psd_checks,
    x_candidate,
    P_candidate,
    slots_candidate);
  if (result.status != LandmarkAugmentStatus::Accepted) {
    return result;
  }
  x_ = std::move(x_candidate);
  P_ = std::move(P_candidate);
  landmark_slots_ = std::move(slots_candidate);
  return result;
}

LandmarkRemoveResult NavigationFilter::remove_landmark(LandmarkId landmark_id)
{
  return remove_landmarks(std::vector<LandmarkId>{landmark_id});
}

LandmarkRemoveResult NavigationFilter::remove_landmarks(
  const std::vector<LandmarkId> & landmark_ids)
{
  arma::vec x_candidate;
  arma::mat P_candidate;
  std::vector<LandmarkSlot> slots_candidate;
  const LandmarkRemoveResult result = try_commit_landmark_removal(
    initialized_,
    x_,
    P_,
    landmark_slots_,
    landmark_ids,
    x_candidate,
    P_candidate,
    slots_candidate);
  if (result.status != LandmarkRemoveStatus::Accepted) {
    return result;
  }
  x_ = std::move(x_candidate);
  P_ = std::move(P_candidate);
  landmark_slots_ = std::move(slots_candidate);
  return result;
}

}  // namespace nam