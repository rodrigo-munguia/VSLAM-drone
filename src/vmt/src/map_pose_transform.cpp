#include "map_pose_transform.hpp"

#include "quat_math.hpp"
#include "rodrigues_quat.hpp"

#include <cmath>
#include <limits>

namespace vmt
{
namespace
{

constexpr double kCovSymTol = 1e-10;
constexpr double kPsdEigTol = 1e-9;
constexpr double kRadialNullTol = 1e-8;

bool vec3_finite(const Vec3d & v)
{
  return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
}

bool mat66_finite(const cv::Matx66d & S)
{
  for (int i = 0; i < 6; ++i) {
    for (int j = 0; j < 6; ++j) {
      if (!std::isfinite(S(i, j))) {
        return false;
      }
    }
  }
  return true;
}

bool mat77_finite(const cv::Matx<double, 7, 7> & S)
{
  for (int i = 0; i < 7; ++i) {
    for (int j = 0; j < 7; ++j) {
      if (!std::isfinite(S(i, j))) {
        return false;
      }
    }
  }
  return true;
}

bool mat77_symmetric(const cv::Matx<double, 7, 7> & S, double tol)
{
  for (int i = 0; i < 7; ++i) {
    for (int j = i + 1; j < 7; ++j) {
      if (std::abs(S(i, j) - S(j, i)) > tol) {
        return false;
      }
    }
  }
  return true;
}

// Symmetrize then check eigenvalues >= -tol (PSD within numerical tolerance).
bool mat77_psd(const cv::Matx<double, 7, 7> & S, double eig_tol)
{
  cv::Matx<double, 7, 7> Sym = 0.5 * (S + S.t());
  cv::Mat evals;
  cv::eigen(cv::Mat(Sym), evals);
  for (int i = 0; i < 7; ++i) {
    if (evals.at<double>(i) < -eig_tol) {
      return false;
    }
  }
  return true;
}

bool radial_null_ok(
  const cv::Matx<double, 7, 7> & R,
  const Quatd & q,
  double tol)
{
  // Expected: R_M [0₃; q] ≈ 0
  cv::Vec<double, 7> v;
  v(0) = 0.0;
  v(1) = 0.0;
  v(2) = 0.0;
  v(3) = q[0];
  v(4) = q[1];
  v(5) = q[2];
  v(6) = q[3];
  const cv::Vec<double, 7> Rv = R * v;
  double n2 = 0.0;
  for (int i = 0; i < 7; ++i) {
    n2 += Rv(i) * Rv(i);
  }
  return std::sqrt(n2) <= tol;
}

void clear_measurement(MapMarkerMeasurement & out)
{
  out = MapMarkerMeasurement{};
}

}  // namespace

bool validate_additional_position_noise(
  const AdditionalPositionNoise & noise, std::string * message)
{
  if (std::isfinite(noise.xy_m) && noise.xy_m >= 0.0 &&
    std::isfinite(noise.z_m) && noise.z_m >= 0.0)
  {
    return true;
  }
  if (message != nullptr) {
    *message =
      "additional_position_noise: xy_m and z_m must be finite and >= 0";
  }
  return false;
}

bool MapPoseTransformer::build_transform_jacobian(
  const Vec3d & rvec_CA,
  const Quatd & q_MC,
  const cv::Matx33d & R_MC,
  Quatd & q_CA_out,
  cv::Matx<double, 7, 6> & G_out)
{
  Quatd q_CA;
  cv::Matx<double, 4, 3> J_qr;
  if (!rodrigues_to_quat_jacobian(rvec_CA, q_CA, J_qr, true)) {
    return false;
  }
  q_CA_out = q_CA;

  cv::Matx44d L;
  quat_left_matrix(q_MC, L);
  const cv::Matx<double, 4, 3> G_r = L * J_qr;

  G_out = cv::Matx<double, 7, 6>::zeros();
  // Top-right: R_MC for ∂p/∂t
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      G_out(i, 3 + j) = R_MC(i, j);
    }
  }
  // Bottom-left: G_r for ∂q/∂r
  for (int i = 0; i < 4; ++i) {
    for (int j = 0; j < 3; ++j) {
      G_out(3 + i, j) = G_r(i, j);
    }
  }
  return true;
}

MapTransformStatus MapPoseTransformer::transform(
  int marker_id,
  Timestamp stamp,
  const PoseCandidate & candidate,
  const CameraPose & camera,
  const PnpCovarianceResult * pnp_cov,
  MapMarkerMeasurement & out) const
{
  clear_measurement(out);
  out.marker_id = marker_id;
  out.stamp = stamp;
  out.reprojection_rmse = candidate.reprojection_rmse;
  out.projected_size_px = candidate.projected_size_px;

  if (!candidate.geometrically_valid) {
    out.status = MapTransformStatus::InvalidPnPPose;
    out.message = "PnP candidate not geometrically valid";
    return out.status;
  }
  if (!vec3_finite(candidate.rvec) || !vec3_finite(candidate.tvec)) {
    out.status = MapTransformStatus::InvalidPnPPose;
    out.message = "PnP rvec/tvec nonfinite";
    return out.status;
  }

  if (stamp == 0 && camera.stamp != 0) {
    // stamp==0 alone is allowed only if camera also uses 0 (tests); otherwise
    // reject mismatched invalid stamps below.
  }
  if (camera.stamp != stamp) {
    out.status = MapTransformStatus::InvalidTimestamp;
    out.message = "camera pose stamp does not match measurement acquisition stamp";
    return out.status;
  }
  if (!vec3_finite(camera.p_MC) || !quat_finite(camera.q_MC) ||
    !quat_is_unit(camera.q_MC))
  {
    out.status = MapTransformStatus::InvalidCameraPose;
    out.message = "camera pose invalid (nonfinite or non-unit quaternion)";
    return out.status;
  }

  Quatd q_MC;
  if (!quat_normalize(camera.q_MC, q_MC)) {
    out.status = MapTransformStatus::InvalidCameraPose;
    out.message = "camera quaternion normalize failed";
    return out.status;
  }

  cv::Matx33d R_MC;
  if (!quat_to_rotation_matrix(q_MC, R_MC)) {
    out.status = MapTransformStatus::InvalidCameraPose;
    out.message = "camera rotation matrix failed";
    return out.status;
  }

  Quatd q_CA;
  cv::Matx<double, 4, 3> J_qr;
  if (!rodrigues_to_quat_jacobian(candidate.rvec, q_CA, J_qr, true)) {
    out.status = MapTransformStatus::ConversionFailure;
    out.message = "Rodrigues→quaternion conversion failed";
    return out.status;
  }

  // p_MA = p_MC + R_MC t_CA
  const Vec3d t_CA = candidate.tvec;
  const Vec3d p_MA = camera.p_MC + R_MC * t_CA;

  // q_MA = q_MC ⊗ q_CA
  Quatd q_MA_raw = quat_multiply(q_MC, q_CA);
  Quatd q_MA;
  if (!quat_normalize(q_MA_raw, q_MA)) {
    out.status = MapTransformStatus::ConversionFailure;
    out.message = "map quaternion normalize failed";
    return out.status;
  }
  if (!vec3_finite(p_MA) || !quat_finite(q_MA)) {
    out.status = MapTransformStatus::NonFiniteResult;
    out.message = "transformed pose nonfinite";
    return out.status;
  }

  out.p_MA = p_MA;
  out.q_MA = q_MA;
  out.pose_valid = true;
  out.status = MapTransformStatus::Ok;
  out.message = "ok";

  // Covariance is optional: valid pose may stand alone.
  if (pnp_cov == nullptr) {
    out.covariance_valid = false;
    return out.status;
  }
  if (!pnp_cov->covariance_valid || pnp_cov->status != CovarianceStatus::Ok) {
    out.covariance_valid = false;
    out.message = "pose ok; originating PnP covariance invalid";
    return out.status;
  }
  if (!mat66_finite(pnp_cov->covariance)) {
    out.covariance_valid = false;
    out.message = "pose ok; PnP covariance nonfinite";
    return out.status;
  }

  cv::Matx<double, 7, 6> G;
  Quatd q_CA_check;
  if (!build_transform_jacobian(candidate.rvec, q_MC, R_MC, q_CA_check, G)) {
    out.covariance_valid = false;
    out.message = "pose ok; transform Jacobian failed (covariance omitted)";
    return MapTransformStatus::Ok;
  }

  // If map quaternion was renormalized after multiply, fold Jn into G's
  // quaternion block. q_MA = normalize(q_MC ⊗ q_CA); Jn acts on ∂q_MA.
  {
    const double n = std::sqrt(
      q_MA_raw[0] * q_MA_raw[0] + q_MA_raw[1] * q_MA_raw[1] +
      q_MA_raw[2] * q_MA_raw[2] + q_MA_raw[3] * q_MA_raw[3]);
    if (n > kQuatNormEps) {
      cv::Matx44d Jn = cv::Matx44d::eye() * (1.0 / n);
      for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
          Jn(i, j) -= (q_MA[i] * q_MA[j]) / n;
        }
      }
      for (int col = 0; col < 3; ++col) {
        cv::Vec4d col_g(
          G(3, col), G(4, col), G(5, col), G(6, col));
        const cv::Vec4d col_n = Jn * col_g;
        G(3, col) = col_n(0);
        G(4, col) = col_n(1);
        G(5, col) = col_n(2);
        G(6, col) = col_n(3);
      }
    }
  }

  for (int i = 0; i < 7; ++i) {
    for (int j = 0; j < 6; ++j) {
      if (!std::isfinite(G(i, j))) {
        out.covariance_valid = false;
        out.message = "pose ok; transform Jacobian nonfinite";
        return MapTransformStatus::Ok;
      }
    }
  }

  // R_M = G Σ Gᵀ
  const cv::Matx66d & Sigma = pnp_cov->covariance;
  const cv::Matx<double, 7, 6> GSigma = G * Sigma;
  cv::Matx<double, 7, 7> R_M = GSigma * G.t();
  // Enforce exact symmetry numerically.
  R_M = 0.5 * (R_M + R_M.t());

  if (!mat77_finite(R_M)) {
    out.covariance_valid = false;
    out.message = "pose ok; map covariance nonfinite";
    return MapTransformStatus::Ok;
  }
  if (!mat77_symmetric(R_M, kCovSymTol)) {
    out.covariance_valid = false;
    out.message = "pose ok; map covariance not symmetric";
    return MapTransformStatus::Ok;
  }
  if (!mat77_psd(R_M, kPsdEigTol)) {
    out.covariance_valid = false;
    out.message = "pose ok; map covariance not PSD within tolerance";
    return MapTransformStatus::Ok;
  }
  // Soft diagnostic — do not invalidate solely on radial null residual.
  (void)radial_null_ok(R_M, q_MA, kRadialNullTol);

  // Added after the visual covariance has passed its own checks, so it cannot
  // hide an invalid one. A nonnegative diagonal keeps R_M symmetric and PSD.
  if (!validate_additional_position_noise(noise_)) {
    out.covariance_valid = false;
    out.message = "pose ok; additional position noise invalid";
    return MapTransformStatus::Ok;
  }
  R_M(0, 0) += noise_.xy_m * noise_.xy_m;
  R_M(1, 1) += noise_.xy_m * noise_.xy_m;
  R_M(2, 2) += noise_.z_m * noise_.z_m;
  if (!mat77_finite(R_M)) {
    out.covariance_valid = false;
    out.message = "pose ok; map covariance nonfinite";
    return MapTransformStatus::Ok;
  }

  out.covariance = R_M;
  out.covariance_valid = true;
  out.message = "ok";
  return MapTransformStatus::Ok;
}

void MapPoseTransformer::transform_all_valid(
  const MarkerPoseResult & pnp_result,
  Timestamp stamp,
  const CameraPose & camera,
  const std::vector<PnpCovarianceResult> * pnp_covs,
  std::vector<MapMarkerMeasurement> & out) const
{
  out.clear();
  for (std::size_t i = 0; i < pnp_result.candidates.size(); ++i) {
    const PoseCandidate & c = pnp_result.candidates[i];
    if (!c.geometrically_valid) {
      continue;
    }
    const PnpCovarianceResult * cov_ptr = nullptr;
    if (pnp_covs != nullptr && i < pnp_covs->size()) {
      cov_ptr = &(*pnp_covs)[i];
    }
    MapMarkerMeasurement m;
    transform(pnp_result.marker_id, stamp, c, camera, cov_ptr, m);
    out.push_back(m);
  }
}

bool flip_measurement_quaternion_sign(MapMarkerMeasurement & m)
{
  if (!m.pose_valid) {
    return false;
  }
  m.q_MA = Quatd(-m.q_MA[0], -m.q_MA[1], -m.q_MA[2], -m.q_MA[3]);
  if (!m.covariance_valid) {
    return true;
  }
  // D = blockdiag(I₃, −I₄)  ⇒  R' = D R Dᵀ
  // Position block unchanged; quaternion block → (+); cross → (−).
  cv::Matx<double, 7, 7> R = m.covariance;
  for (int i = 0; i < 3; ++i) {
    for (int j = 3; j < 7; ++j) {
      R(i, j) = -R(i, j);
      R(j, i) = -R(j, i);
    }
  }
  // Quaternion–quaternion block: (−I) S (−I) = S — unchanged.
  m.covariance = R;
  return true;
}

}  // namespace vmt
