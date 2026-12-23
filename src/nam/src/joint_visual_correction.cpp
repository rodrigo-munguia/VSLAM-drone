#include "joint_visual_correction.hpp"

#include "covariance_math.hpp"
#include "navigation_filter.hpp"
#include "visual_frame_correction.hpp"
#include "visual_jacobians.hpp"
#include "visual_measurements.hpp"

#include <cmath>
#include <limits>
#include <unordered_set>

namespace nam
{
namespace
{

bool measurement_covariance_is_pd(const arma::mat & R, double tol)
{
  const double scale = std::max(1.0, arma::abs(R).max());
  if (arma::abs(R - R.t()).max() > nam::kCovSymmetryTol * scale) {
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

bool pixel_in_image(
  double u, double v, const CameraModelConfig & cam)
{
  if (!std::isfinite(u) || !std::isfinite(v) || u < 0.0 || v < 0.0) {
    return false;
  }
  const auto & K = cam.intrinsics;
  if (K.width <= 0 || K.height <= 0) {
    return false;
  }
  return u <= static_cast<double>(K.width - 1) &&
         v <= static_cast<double>(K.height - 1);
}

}  // namespace

bool assemble_joint_visual_observations(
  NavigationFilter & filter,
  VisualFrameObservations & frame,
  const CameraModelConfig & camera_model,
  std::vector<JointVisualObservationBlock> & blocks_out,
  JointVisualCorrectionResult & stats)
{
  blocks_out.clear();
  stats = JointVisualCorrectionResult{};

  admit_visual_frame_observations(frame, filter, &camera_model);

  const NavigationState nav = filter.state();
  const InnovationGatingConfig gate = filter.visual_config().gating;
  const arma::mat R_default = filter.visual_config().default_R_uv();

  for (auto & obs : frame.observations) {
    if (obs.eligibility != VisualObservationEligibility::Eligible) {
      ++stats.rejected_observations;
      continue;
    }
    if (!pixel_in_image(obs.u, obs.v, camera_model)) {
      obs.eligibility = VisualObservationEligibility::RejectedInvalidPixel;
      ++stats.rejected_observations;
      continue;
    }
    const auto i0_opt = filter.landmark_state_index(obs.landmark_id);
    const auto m_opt = filter.landmark_position(obs.landmark_id);
    if (!i0_opt || !m_opt) {
      obs.eligibility = VisualObservationEligibility::RejectedRemovedLandmark;
      ++stats.rejected_observations;
      continue;
    }

    LandmarkProjectionJacobians jac;
    if (!compute_landmark_projection_jacobians(
          nav, *m_opt, camera_model, jac) ||
        !projection_is_geometrically_valid(jac.status))
    {
      obs.eligibility = VisualObservationEligibility::RejectedInvalidPixel;
      ++stats.rejected_observations;
      ++stats.numerical_failures;
      continue;
    }

    JointVisualObservationBlock b;
    b.landmark_id = obs.landmark_id;
    b.state_index0 = *i0_opt;
    b.z(0) = obs.u;
    b.z(1) = obs.v;
    b.h = jac.pixel;
    b.H_R = arma::mat::fixed<2, 13>(jac.H_R);
    b.H_m = jac.H_m;
    b.R_uv = R_default;

    // Optional per-observation NIS gating at the common prior.
    if (gate.enabled) {
      arma::mat C_i;
      arma::mat S_i;
      if (!compute_visual_state_measurement_cross_covariance(
            filter.augmented_covariance(), b.H_R, b.H_m, b.state_index0, C_i) ||
          !compute_visual_innovation_covariance(
            C_i, b.H_R, b.H_m, b.state_index0, b.R_uv, S_i) ||
          !measurement_covariance_is_pd(S_i, nam::kMeasCovPdTol))
      {
        obs.eligibility = VisualObservationEligibility::RejectedInvalidPixel;
        ++stats.rejected_observations;
        ++stats.numerical_failures;
        continue;
      }
      const arma::vec innov = b.z - b.h;
      arma::vec y;
      if (!arma::solve(y, S_i, innov, arma::solve_opts::likely_sympd)) {
        ++stats.numerical_failures;
        ++stats.rejected_observations;
        continue;
      }
      const double nis = arma::as_scalar(innov.t() * y);
      if (!std::isfinite(nis) || nis > gate.nis_threshold) {
        obs.eligibility = VisualObservationEligibility::RejectedInvalidPixel;
        ++stats.gated_observations;
        ++stats.rejected_observations;
        continue;
      }
    }

    blocks_out.push_back(b);
  }

  stats.accepted_corrections = blocks_out.size();
  stats.measurement_dim = static_cast<arma::uword>(2 * blocks_out.size());
  return true;
}

bool compute_joint_visual_cross_covariance(
  const arma::mat & P,
  const std::vector<JointVisualObservationBlock> & blocks,
  arma::mat & C_out)
{
  const arma::uword D = P.n_rows;
  const arma::uword M = static_cast<arma::uword>(blocks.size());
  const arma::uword k = 2 * M;
  if (P.n_cols != D || M == 0 || static_cast<int>(D) < kNavStateDim + 3) {
    return false;
  }

  // P_nav once: D×13 view multiply without repeated deep copies of all of P.
  const arma::mat P_nav = P.cols(0, static_cast<arma::uword>(kNavStateDim - 1));
  C_out.set_size(D, k);

  for (arma::uword i = 0; i < M; ++i) {
    const auto & b = blocks[i];
    const arma::uword i0 = static_cast<arma::uword>(b.state_index0);
    if (i0 + 2 >= D) {
      return false;
    }
    const arma::mat P_lm = P.cols(i0, i0 + 2);
    C_out.cols(2 * i, 2 * i + 1) = P_nav * b.H_R.t() + P_lm * b.H_m.t();
  }
  return is_finite_mat(C_out);
}

bool compute_joint_visual_innovation_covariance(
  const arma::mat & C,
  const std::vector<JointVisualObservationBlock> & blocks,
  arma::mat & S_out)
{
  const arma::uword M = static_cast<arma::uword>(blocks.size());
  const arma::uword k = 2 * M;
  if (C.n_cols != k || C.n_rows < static_cast<arma::uword>(kNavStateDim) || M == 0) {
    return false;
  }

  S_out.zeros(k, k);
  // C_R once — avoid M deep copies of the navigation rows of C.
  const arma::mat C_R = C.rows(0, static_cast<arma::uword>(kNavStateDim - 1));
  for (arma::uword i = 0; i < M; ++i) {
    const auto & bi = blocks[i];
    const arma::uword i0 = static_cast<arma::uword>(bi.state_index0);
    if (i0 + 2 >= C.n_rows) {
      return false;
    }
    // S_i,: = H_R,i C_R,: + H_m,i C_m_i,:
    const arma::mat C_mi = C.rows(i0, i0 + 2);
    S_out.rows(2 * i, 2 * i + 1) = bi.H_R * C_R + bi.H_m * C_mi;
    S_out.submat(2 * i, 2 * i, 2 * i + 1, 2 * i + 1) += bi.R_uv;
  }
  S_out = 0.5 * (S_out + S_out.t());
  return is_finite_mat(S_out);
}

MeasurementUpdateStatus apply_joint_visual_correction(
  arma::vec & x,
  arma::mat & P,
  const std::vector<JointVisualObservationBlock> & blocks,
  const arma::mat & C,
  const arma::mat & S,
  VisualUpdateMode mode,
  const VisualCorrectionMathConfig & cfg,
  double * joint_nis_out)
{
  const arma::uword D = P.n_rows;
  const arma::uword M = static_cast<arma::uword>(blocks.size());
  const arma::uword k = 2 * M;
  if (P.n_cols != D || x.n_elem != D || C.n_rows != D || C.n_cols != k ||
      S.n_rows != k || S.n_cols != k || M == 0)
  {
    return MeasurementUpdateStatus::InvalidInput;
  }
  if (!is_finite_vec(x) || !is_finite_mat(P) || !is_finite_mat(C) || !is_finite_mat(S)) {
    return MeasurementUpdateStatus::InvalidInput;
  }
  if (!measurement_covariance_is_pd(S, cfg.meas_cov_pd_tol)) {
    return MeasurementUpdateStatus::NumericalFailure;
  }
  // cfg.meas_cov_pd_tol used above.

  arma::vec r(k);
  for (arma::uword i = 0; i < M; ++i) {
    r.subvec(2 * i, 2 * i + 1) = blocks[i].z - blocks[i].h;
  }
  if (!is_finite_vec(r)) {
    return MeasurementUpdateStatus::InvalidInput;
  }

  arma::vec y_nis;
  if (!arma::solve(y_nis, S, r, arma::solve_opts::likely_sympd)) {
    return MeasurementUpdateStatus::NumericalFailure;
  }
  const double nis = arma::as_scalar(r.t() * y_nis);
  if (!std::isfinite(nis)) {
    return MeasurementUpdateStatus::NumericalFailure;
  }
  if (joint_nis_out != nullptr) {
    *joint_nis_out = nis;
  }

  if (mode == VisualUpdateMode::MappingOnly) {
    // Solve only map gain rows: S K_Mᵀ = C_Mᵀ  (skip navigation gain).
    const arma::mat C_R = C.rows(0, static_cast<arma::uword>(kNavStateDim - 1));
    const arma::mat C_M = C.rows(
      static_cast<arma::uword>(kNavStateDim), D - 1);
    arma::mat K_M;
    if (!solve_visual_kalman_gain(C_M, S, K_M)) {
      return MeasurementUpdateStatus::NumericalFailure;
    }

    x.subvec(static_cast<arma::uword>(kNavStateDim), D - 1) += K_M * r;
    // x_R unchanged (never written).

    // Covariance block update (exact-arithmetic Joseph with K_nav=0):
    //   P_RR unchanged
    //   P_RM ← P_RM − C_R K_Mᵀ
    //   P_MM ← P_MM − K_M C_Mᵀ
    arma::mat P_RM = P.submat(
      0, kNavStateDim, kNavStateDim - 1, D - 1);
    P_RM -= C_R * K_M.t();
    P.submat(0, kNavStateDim, kNavStateDim - 1, D - 1) = P_RM;
    P.submat(kNavStateDim, 0, D - 1, kNavStateDim - 1) = P_RM.t();

    arma::mat P_MM = P.submat(kNavStateDim, kNavStateDim, D - 1, D - 1);
    P_MM -= K_M * C_M.t();
    P_MM = 0.5 * (P_MM + P_MM.t());
    P.submat(kNavStateDim, kNavStateDim, D - 1, D - 1) = P_MM;
    // P_RR never written.
  } else {
    arma::mat K;
    if (!solve_visual_kalman_gain(C, S, K)) {
      return MeasurementUpdateStatus::NumericalFailure;
    }
    x += K * r;
    // FullState: P⁺ = P − K Cᵀ  (≡ Joseph when K S = C), then symmetrize + quat.
    P -= K * C.t();
    P = 0.5 * (P + P.t());
    if (!normalize_quaternion_state_covariance(x, P)) {
      return MeasurementUpdateStatus::NumericalFailure;
    }
    P = 0.5 * (P + P.t());
    if (std::abs(arma::norm(x.subvec(0, 3)) - 1.0) > kUnitQuatTol) {
      return MeasurementUpdateStatus::NumericalFailure;
    }
  }

  if (!is_finite_vec(x) || !is_finite_mat(P)) {
    return MeasurementUpdateStatus::NumericalFailure;
  }
  return MeasurementUpdateStatus::Accepted;
}

VisualFrameCorrectionResult apply_visual_frame_corrections_joint(
  NavigationFilter & filter,
  VisualFrameObservations & frame,
  const CameraModelConfig & camera_model)
{
  VisualFrameCorrectionResult out;
  if (frame.frame_dispatched) {
    out.status = VisualFrameCorrectionStatus::Failed;
    return out;
  }

  std::vector<JointVisualObservationBlock> blocks;
  JointVisualCorrectionResult stats;
  if (!assemble_joint_visual_observations(
        filter, frame, camera_model, blocks, stats))
  {
    out.status = VisualFrameCorrectionStatus::Failed;
    frame.frame_dispatched = true;
    return out;
  }
  out.rejected_observations = stats.rejected_observations;
  out.gated_observations = stats.gated_observations;
  out.numerical_failures = stats.numerical_failures;

  if (blocks.empty()) {
    out.status = VisualFrameCorrectionStatus::EmptyOpportunity;
    frame.frame_dispatched = true;
    return out;
  }

  double joint_nis = std::numeric_limits<double>::quiet_NaN();
  const MeasurementUpdateStatus st =
    filter.apply_joint_visual_update(blocks, &joint_nis);

  if (st != MeasurementUpdateStatus::Accepted) {
    out.status = VisualFrameCorrectionStatus::Failed;
    ++out.numerical_failures;
    frame.frame_dispatched = true;
    return out;
  }

  out.accepted_corrections = static_cast<std::uint32_t>(blocks.size());
  out.status = (out.rejected_observations > 0)
                 ? VisualFrameCorrectionStatus::PartialApplied
                 : VisualFrameCorrectionStatus::Applied;
  frame.frame_dispatched = true;
  (void)joint_nis;
  return out;
}

bool joint_visual_dense_joseph_reference(
  const arma::vec & x_prior,
  const arma::mat & P_prior,
  const std::vector<JointVisualObservationBlock> & blocks,
  VisualUpdateMode mode,
  arma::vec & x_out,
  arma::mat & P_out)
{
  const arma::uword D = P_prior.n_rows;
  const arma::uword M = static_cast<arma::uword>(blocks.size());
  const arma::uword k = 2 * M;
  if (M == 0 || P_prior.n_cols != D || x_prior.n_elem != D) {
    return false;
  }

  arma::mat H = arma::zeros(k, D);
  arma::vec z(k);
  arma::vec h(k);
  arma::mat R = arma::zeros(k, k);
  for (arma::uword i = 0; i < M; ++i) {
    const auto & b = blocks[i];
    const arma::uword i0 = static_cast<arma::uword>(b.state_index0);
    H.submat(2 * i, 0, 2 * i + 1, kNavStateDim - 1) = b.H_R;
    H.submat(2 * i, i0, 2 * i + 1, i0 + 2) = b.H_m;
    z.subvec(2 * i, 2 * i + 1) = b.z;
    h.subvec(2 * i, 2 * i + 1) = b.h;
    R.submat(2 * i, 2 * i, 2 * i + 1, 2 * i + 1) = b.R_uv;
  }

  const arma::mat C_ref = P_prior * H.t();
  const arma::mat S_ref = H * P_prior * H.t() + R;
  arma::mat K_ref;
  if (!solve_visual_kalman_gain(C_ref, 0.5 * (S_ref + S_ref.t()), K_ref)) {
    return false;
  }
  apply_visual_gain_policy(mode, K_ref);

  const arma::vec innov = z - h;
  const arma::mat I = arma::eye(D, D);
  const arma::mat KH = K_ref * H;
  P_out = (I - KH) * P_prior * (I - KH).t() + K_ref * R * K_ref.t();
  x_out = x_prior + K_ref * innov;

  if (mode == VisualUpdateMode::MappingOnly) {
    x_out.subvec(0, kNavStateDim - 1) = x_prior.subvec(0, kNavStateDim - 1);
    P_out.submat(0, 0, kNavStateDim - 1, kNavStateDim - 1) =
      P_prior.submat(0, 0, kNavStateDim - 1, kNavStateDim - 1);
    P_out.submat(0, kNavStateDim, kNavStateDim - 1, D - 1) =
      0.5 * (P_out.submat(0, kNavStateDim, kNavStateDim - 1, D - 1) +
             P_out.submat(kNavStateDim, 0, D - 1, kNavStateDim - 1).t());
    P_out.submat(kNavStateDim, 0, D - 1, kNavStateDim - 1) =
      P_out.submat(0, kNavStateDim, kNavStateDim - 1, D - 1).t();
    if (D > static_cast<arma::uword>(kNavStateDim)) {
      arma::mat P_MM = P_out.submat(kNavStateDim, kNavStateDim, D - 1, D - 1);
      P_MM = 0.5 * (P_MM + P_MM.t());
      P_out.submat(kNavStateDim, kNavStateDim, D - 1, D - 1) = P_MM;
    }
    P_out.submat(0, 0, kNavStateDim - 1, kNavStateDim - 1) =
      P_prior.submat(0, 0, kNavStateDim - 1, kNavStateDim - 1);
  } else {
    P_out = 0.5 * (P_out + P_out.t());
    if (!normalize_quaternion_state_covariance(x_out, P_out)) {
      return false;
    }
    P_out = 0.5 * (P_out + P_out.t());
  }
  return is_finite_vec(x_out) && is_finite_mat(P_out);
}

}  // namespace nam
