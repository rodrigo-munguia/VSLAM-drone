#include "landmark_initialization.hpp"

#include "augmented_state_layout.hpp"
#include "camera_distortion.hpp"
#include "camera_model.hpp"
#include "nam_types.hpp"
#include "quaternion_math.hpp"
#include "visual_jacobians.hpp"
#include "visual_measurements.hpp"

#include <cmath>

namespace nam
{
namespace
{

LandmarkAugmentResult fail_g(LandmarkAugmentStatus st)
{
  LandmarkAugmentResult r;
  r.status = st;
  return r;
}

bool chol_psd_3(const arma::mat & M)
{
  if (M.n_rows != 3 || M.n_cols != 3 || !is_finite_mat(M)) {
    return false;
  }
  arma::mat L;
  return arma::chol(L, 0.5 * (M + M.t()), "lower");
}

}  // namespace

bool LandmarkInitializationConfig::is_valid() const
{
  return triangulation.is_valid() && Sigma_init_uv > 0.0 &&
         Sigma_init_depth > 0.0 && parallax_sin_floor > 0.0 &&
         depth_variance_floor >= 0.0 && max_init_attempts_per_frame > 0 &&
         max_grouped_births_per_frame > 0 &&
         std::isfinite(Sigma_init_uv) && std::isfinite(Sigma_init_depth) &&
         progressive.is_valid() &&
         std::isfinite(Landmark_init_min_velocity_mps) &&
         Landmark_init_min_velocity_mps >= 0.0 &&
         std::isfinite(Landmark_init_max_tilt_rate_radps) &&
         Landmark_init_max_tilt_rate_radps >= 0.0;
}

bool compute_depth_ray_initialization_jacobian(
  const NavigationState & nav,
  const CameraModelConfig & camera,
  double u,
  double v,
  double depth_m,
  arma::mat & J_R_3_by_13,
  arma::mat & J_nu_3_by_3)
{
  if (!nav.is_finite() || !validate_camera_model(camera) || depth_m <= 0.0 ||
      !std::isfinite(u) || !std::isfinite(v) || !std::isfinite(depth_m))
  {
    return false;
  }

  CameraPose pose;
  if (!compute_camera_pose(nav, camera, pose)) {
    return false;
  }
  BearingResult br;
  if (!bearing_from_pixel(u, v, camera.intrinsics, camera.radial_domain, br, true)) {
    return false;
  }
  const arma::vec::fixed<3> b_raw = br.bearing;
  const double bn = arma::norm(b_raw);
  if (bn < 1e-15 || std::abs(b_raw(2)) < 1e-12) {
    return false;
  }
  const arma::vec::fixed<3> b_C = b_raw / bn;
  const arma::mat::fixed<3, 3> N =
    arma::eye<arma::mat>(3, 3) - b_C * b_C.t();
  const arma::mat::fixed<3, 2> dbC_duv = (N / bn) * br.jacobian_pixel;

  arma::mat::fixed<3, 3> R_AC;
  if (!camera_to_ahrs_rotation(camera.extrinsics, R_AC)) {
    return false;
  }
  arma::mat::fixed<3, 3> R_WA;
  if (!rotation_matrix_WB(nav.quaternion(), R_WA)) {
    return false;
  }

  // s chosen so camera-frame Z equals depth_m along the (unnormalized) bearing.
  const double s = depth_m / b_C(2);
  const arma::vec::fixed<3> v_A = camera.extrinsics.p_AC + s * (R_AC * b_C);

  // ∂(R v)/∂q = −R ∂(Rᵀ w)/∂q |_{w=Rv}
  arma::mat::fixed<3, 4> J_RTw;
  const arma::vec::fixed<3> w = R_WA * v_A;
  if (!rotated_vector_quaternion_jacobian(nav.quaternion(), w, J_RTw)) {
    return false;
  }
  const arma::mat::fixed<3, 4> J_q = -R_WA * J_RTw;

  J_R_3_by_13.zeros(3, kNavStateDim);
  J_R_3_by_13.cols(0, 3) = J_q;
  J_R_3_by_13.cols(7, 9) = arma::eye<arma::mat>(3, 3);

  const arma::mat::fixed<3, 3> R_WC = pose.R_WC;
  const arma::rowvec::fixed<2> dbz = dbC_duv.row(2);
  const arma::mat::fixed<3, 2> dm_duv =
    R_WC * (s * dbC_duv + b_C * ((-depth_m / (b_C(2) * b_C(2))) * dbz));

  J_nu_3_by_3.zeros(3, 3);
  J_nu_3_by_3.cols(0, 1) = dm_duv;
  J_nu_3_by_3.col(2) = R_WC * b_C / b_C(2);
  return is_finite_mat(J_R_3_by_13) && is_finite_mat(J_nu_3_by_3);
}

bool build_initialization_covariance(
  const arma::mat & P,
  const NavigationState & nav,
  const CameraModelConfig & camera,
  const TriangulationResult & geometry,
  double u_current,
  double v_current,
  const LandmarkInitializationConfig & cfg,
  arma::mat & C_out,
  arma::mat & P_new_out,
  arma::mat & J_R_out,
  arma::mat & R_cond_out)
{
  if (!cfg.is_valid() || geometry.status != TriangulationStatus::Eligible) {
    return false;
  }
  arma::mat J_nu;
  if (!compute_depth_ray_initialization_jacobian(
        nav, camera, u_current, v_current, geometry.depth_current_m, J_R_out,
        J_nu))
  {
    return false;
  }

  const double s_par =
    std::max(std::sin(geometry.parallax_rad), cfg.parallax_sin_floor);
  const double sig_d = cfg.Sigma_init_depth / s_par;
  arma::mat::fixed<3, 3> R_nu;
  R_nu.zeros();
  R_nu(0, 0) = cfg.Sigma_init_uv * cfg.Sigma_init_uv;
  R_nu(1, 1) = cfg.Sigma_init_uv * cfg.Sigma_init_uv;
  R_nu(2, 2) = std::max(sig_d * sig_d, cfg.depth_variance_floor);

  R_cond_out = J_nu * R_nu * J_nu.t();
  return build_navigation_dependent_landmark_covariance(
    P, J_R_out, R_cond_out, C_out, P_new_out);
}

LandmarkInitProduct evaluate_landmark_initialization(
  const LandmarkInitCandidate & candidate,
  const CameraPoseHistory & poses,
  const arma::mat & P,
  const NavigationState & nav,
  const CameraModelConfig & camera,
  const LandmarkInitializationConfig & cfg)
{
  LandmarkInitProduct out;
  if (!cfg.is_valid() || candidate.proposed_id == 0) {
    out.status = TriangulationStatus::InvalidInput;
    return out;
  }
  out.geometry = triangulate_candidate(
    candidate.views, poses, camera, cfg.triangulation);
  out.status = out.geometry.status;
  if (out.geometry.status != TriangulationStatus::Eligible) {
    return out;
  }
  const auto & cur = candidate.views.back();
  if (!build_initialization_covariance(
        P, nav, camera, out.geometry, cur.u, cur.v, cfg, out.cross_covariance,
        out.landmark_covariance, out.J_R, out.R_cond))
  {
    out.status = TriangulationStatus::IllConditionedGeometry;
    return out;
  }
  out.landmark_id = candidate.proposed_id;
  out.position_world = out.geometry.position_world;
  out.status = TriangulationStatus::Eligible;
  return out;
}

LandmarkAugmentResult try_commit_grouped_landmark_augmentation(
  bool initialized,
  std::size_t max_landmarks,
  const arma::vec & x,
  const arma::mat & P,
  const std::vector<LandmarkSlot> & slots,
  const std::vector<GroupedLandmarkBirth> & births,
  bool fast_construction_psd_checks,
  arma::vec & x_out,
  arma::mat & P_out,
  std::vector<LandmarkSlot> & slots_out)
{
  if (!initialized) {
    return fail_g(LandmarkAugmentStatus::Uninitialized);
  }
  if (births.empty()) {
    return fail_g(LandmarkAugmentStatus::InvalidInput);
  }
  const std::size_t L = births.size();
  if (slots.size() + L > max_landmarks) {
    return fail_g(LandmarkAugmentStatus::CapacityExceeded);
  }

  const arma::uword D = x.n_elem;
  if (P.n_rows != D || P.n_cols != D || !is_finite_vec(x) || !is_finite_mat(P)) {
    return fail_g(LandmarkAugmentStatus::InvalidInput);
  }

  arma::mat J_stack(3 * L, kNavStateDim, arma::fill::zeros);
  arma::mat R_cond(3 * L, 3 * L, arma::fill::zeros);
  arma::vec m_stack(3 * L);
  std::vector<LandmarkSlot> slots_try = slots;

  for (std::size_t i = 0; i < L; ++i) {
    const auto & b = births[i];
    if (b.id == 0 || !b.position.is_finite() || b.J_R.n_rows != 3 ||
        b.J_R.n_cols != static_cast<arma::uword>(kNavStateDim) ||
        b.R_cond.n_rows != 3 || b.R_cond.n_cols != 3)
    {
      return fail_g(LandmarkAugmentStatus::InvalidInput);
    }
    for (const auto & s : slots_try) {
      if (s.id == b.id) {
        return fail_g(LandmarkAugmentStatus::DuplicateIdentity);
      }
    }
    for (std::size_t j = 0; j < i; ++j) {
      if (births[j].id == b.id) {
        return fail_g(LandmarkAugmentStatus::DuplicateIdentity);
      }
    }
    if (!chol_psd_3(b.R_cond)) {
      return fail_g(LandmarkAugmentStatus::CovarianceRejected);
    }
    J_stack.rows(3 * i, 3 * i + 2) = b.J_R;
    R_cond.submat(3 * i, 3 * i, 3 * i + 2, 3 * i + 2) = b.R_cond;
    m_stack.subvec(3 * i, 3 * i + 2) = b.position;
    slots_try.push_back(LandmarkSlot{b.id});
  }

  arma::mat C = P.cols(0, kNavStateDim - 1) * J_stack.t();
  if (!landmark_augment_quaternion_cross_ok(x.subvec(0, kNavStateDim - 1), C)) {
    return fail_g(LandmarkAugmentStatus::CovarianceRejected);
  }
  const arma::mat P_rr = P.submat(0, 0, kNavStateDim - 1, kNavStateDim - 1);
  arma::mat P_birth = J_stack * P_rr * J_stack.t() + R_cond;
  P_birth = 0.5 * (P_birth + P_birth.t());

  arma::mat P_aug(D + 3 * L, D + 3 * L, arma::fill::zeros);
  P_aug.submat(0, 0, D - 1, D - 1) = P;
  P_aug.submat(0, D, D - 1, D + 3 * L - 1) = C;
  P_aug.submat(D, 0, D + 3 * L - 1, D - 1) = C.t();
  P_aug.submat(D, D, D + 3 * L - 1, D + 3 * L - 1) = P_birth;

  arma::vec x_aug(D + 3 * L);
  x_aug.subvec(0, D - 1) = x;
  x_aug.subvec(D, D + 3 * L - 1) = m_stack;

  if (fast_construction_psd_checks) {
    if (!is_finite_mat(P_aug) || !is_finite_vec(x_aug)) {
      return fail_g(LandmarkAugmentStatus::CovarianceRejected);
    }
  } else if (
    !validate_augmented_covariance_candidate(P_aug) ||
    !validate_augmented_estimate_candidate(x_aug, P_aug, slots_try))
  {
    return fail_g(LandmarkAugmentStatus::CovarianceRejected);
  }

  x_out = std::move(x_aug);
  P_out = std::move(P_aug);
  slots_out = std::move(slots_try);
  LandmarkAugmentResult ok;
  ok.status = LandmarkAugmentStatus::Accepted;
  return ok;
}

}  // namespace nam
