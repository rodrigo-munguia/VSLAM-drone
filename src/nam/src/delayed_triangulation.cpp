#include "delayed_triangulation.hpp"

#include "camera_distortion.hpp"
#include "epipolar_geometry.hpp"
#include "nam_types.hpp"
#include "visual_measurements.hpp"

#include <algorithm>
#include <cmath>

namespace nam
{
namespace
{

bool triangulation_config_ok(const TriangulationConfig & cfg)
{
  return cfg.min_observations >= 2 && cfg.max_views >= 2 &&
         cfg.min_baseline_m > 0.0 && cfg.min_parallax_rad > 0.0 &&
         cfg.max_reprojection_error_px > 0.0 && cfg.min_depth_m > 0.0 &&
         cfg.max_depth_m > cfg.min_depth_m && cfg.conditioning_tol > 0.0 &&
         std::isfinite(cfg.min_baseline_m) && std::isfinite(cfg.min_parallax_rad) &&
         std::isfinite(cfg.max_epipolar_sin) && cfg.max_epipolar_sin >= 0.0 &&
         std::isfinite(cfg.min_epipolar_baseline_m) &&
         cfg.min_epipolar_baseline_m >= 0.0 &&
         std::isfinite(cfg.max_pair_depth_rel) && cfg.max_pair_depth_rel >= 0.0;
}

// Two-view linear triangulation → depth along camera-1 Z. Returns false on fail.
bool two_view_depth_cam1(
  const arma::vec::fixed<3> & b1_W,
  const CameraPose & pose1,
  const arma::vec::fixed<3> & b2_W,
  const CameraPose & pose2,
  double min_depth,
  double max_depth,
  double & depth1_out)
{
  arma::mat A(3, 3, arma::fill::zeros);
  arma::vec b(3, arma::fill::zeros);
  const arma::mat::fixed<3, 3> A1 =
    arma::eye<arma::mat>(3, 3) - b1_W * b1_W.t();
  const arma::mat::fixed<3, 3> A2 =
    arma::eye<arma::mat>(3, 3) - b2_W * b2_W.t();
  A = A1 + A2;
  b = A1 * pose1.p_WC + A2 * pose2.p_WC;
  arma::vec m;
  if (!arma::solve(m, A, b, arma::solve_opts::likely_sympd) || m.n_elem != 3 ||
      !m.is_finite())
  {
    return false;
  }
  const arma::vec::fixed<3> m_C1 =
    pose1.R_WC.t() * (arma::vec::fixed<3>(m) - pose1.p_WC);
  if (!m_C1.is_finite() || m_C1(2) < min_depth || m_C1(2) > max_depth) {
    return false;
  }
  depth1_out = m_C1(2);
  return true;
}

double angle_between(const arma::vec::fixed<3> & a, const arma::vec::fixed<3> & b)
{
  const double na = arma::norm(a);
  const double nb = arma::norm(b);
  if (na < 1e-15 || nb < 1e-15) {
    return 0.0;
  }
  const double c = std::clamp(arma::as_scalar(a.t() * b) / (na * nb), -1.0, 1.0);
  return std::acos(c);
}

}  // namespace

bool TriangulationConfig::is_valid() const
{
  return triangulation_config_ok(*this);
}

bool world_bearing_from_pixel(
  double u,
  double v,
  const CameraPose & pose,
  const CameraModelConfig & camera,
  arma::vec::fixed<3> & bearing_world_out)
{
  if (!validate_camera_model(camera) || !std::isfinite(u) || !std::isfinite(v)) {
    return false;
  }
  BearingResult br;
  if (!bearing_from_pixel(u, v, camera.intrinsics, camera.radial_domain, br, false)) {
    return false;
  }
  const arma::vec::fixed<3> b_C = br.bearing / arma::norm(br.bearing);
  bearing_world_out = pose.R_WC * b_C;
  const double n = arma::norm(bearing_world_out);
  if (n < 1e-15 || !std::isfinite(n)) {
    return false;
  }
  bearing_world_out /= n;
  return true;
}

TriangulationResult triangulate_candidate(
  const std::vector<TriangulationView> & views,
  const CameraPoseHistory & poses,
  const CameraModelConfig & camera,
  const TriangulationConfig & cfg)
{
  TriangulationResult out;
  if (!cfg.is_valid() || !validate_camera_model(camera)) {
    out.status = TriangulationStatus::InvalidInput;
    return out;
  }
  if (static_cast<int>(views.size()) < cfg.min_observations) {
    out.status = TriangulationStatus::NotEnoughObservations;
    return out;
  }

  for (const auto & v : views) {
    if (v.target_excluded) {
      out.status = TriangulationStatus::TargetExcluded;
      return out;
    }
  }

  // Resolve poses for all views; require matching calibration.
  struct Resolved
  {
    std::size_t index = 0;
    TriangulationView view;
    CameraPoseRecord record;
    arma::vec::fixed<3> bearing_W;
  };
  std::vector<Resolved> resolved;
  resolved.reserve(views.size());
  const std::uint64_t cal0 = views.front().calibration_generation;

  for (std::size_t i = 0; i < views.size(); ++i) {
    const auto & v = views[i];
    if (v.calibration_generation != cal0) {
      out.status = TriangulationStatus::CalibrationMismatch;
      return out;
    }
    auto rec = poses.find(v.acquisition_stamp);
    if (!rec.has_value()) {
      out.status = TriangulationStatus::MissingHistoricalPose;
      return out;
    }
    if (rec->calibration_generation != cal0) {
      out.status = TriangulationStatus::CalibrationMismatch;
      return out;
    }
    arma::vec::fixed<3> bW;
    if (!world_bearing_from_pixel(v.u, v.v, rec->pose, camera, bW)) {
      out.status = TriangulationStatus::InvalidBearing;
      return out;
    }
    resolved.push_back(Resolved{i, v, *rec, bW});
  }

  // Select birth (first) and current (last); optionally best mid by parallax.
  std::vector<std::size_t> sel;
  sel.push_back(0);
  if (resolved.size() > 2) {
    double best_par = -1.0;
    std::size_t best_i = 0;
    for (std::size_t i = 1; i + 1 < resolved.size(); ++i) {
      const double a = angle_between(resolved.front().bearing_W, resolved[i].bearing_W);
      if (a > best_par) {
        best_par = a;
        best_i = i;
      }
    }
    if (best_i > 0) {
      sel.push_back(best_i);
    }
  }
  sel.push_back(resolved.size() - 1);
  // Unique preserve order.
  sel.erase(std::unique(sel.begin(), sel.end()), sel.end());
  while (static_cast<int>(sel.size()) > cfg.max_views) {
    sel.erase(sel.begin() + 1);
  }

  double max_par = 0.0;
  double max_base = 0.0;
  for (std::size_t a = 0; a < sel.size(); ++a) {
    for (std::size_t b = a + 1; b < sel.size(); ++b) {
      max_par = std::max(
        max_par,
        angle_between(resolved[sel[a]].bearing_W, resolved[sel[b]].bearing_W));
      max_base = std::max(
        max_base,
        arma::norm(
          resolved[sel[a]].record.pose.p_WC - resolved[sel[b]].record.pose.p_WC));
    }
  }
  out.parallax_rad = max_par;
  out.baseline_m = max_base;

  if (max_base < cfg.min_baseline_m) {
    out.status = TriangulationStatus::InsufficientBaseline;
    return out;
  }
  if (max_par < cfg.min_parallax_rad) {
    out.status = TriangulationStatus::InsufficientParallax;
    return out;
  }

  arma::mat A(3, 3, arma::fill::zeros);
  arma::vec b(3, arma::fill::zeros);
  for (std::size_t si : sel) {
    const auto & r = resolved[si];
    const arma::mat::fixed<3, 3> Ai =
      arma::eye<arma::mat>(3, 3) - r.bearing_W * r.bearing_W.t();
    A += Ai;
    b += Ai * r.record.pose.p_WC;
  }

  arma::vec m;
  if (!arma::solve(m, A, b, arma::solve_opts::likely_sympd) || m.n_elem != 3 ||
      !is_finite_vec(m))
  {
    out.status = TriangulationStatus::IllConditionedGeometry;
    return out;
  }

  arma::vec eigval;
  if (!arma::eig_sym(eigval, 0.5 * (A + A.t())) || eigval.min() < cfg.conditioning_tol) {
    out.status = TriangulationStatus::IllConditionedGeometry;
    return out;
  }
  out.conditioning = eigval.min() / std::max(eigval.max(), 1e-15);

  // Depth / cheirality in each contributing camera.
  for (std::size_t si : sel) {
    const auto & r = resolved[si];
    const arma::vec::fixed<3> m_C =
      r.record.pose.R_WC.t() * (m - r.record.pose.p_WC);
    if (!m_C.is_finite() || m_C(2) < cfg.min_depth_m || m_C(2) > cfg.max_depth_m) {
      out.status = TriangulationStatus::InvalidDepth;
      return out;
    }
  }

  const auto & cur = resolved.back();
  {
    const arma::vec::fixed<3> m_C_cur =
      cur.record.pose.R_WC.t() * (arma::vec::fixed<3>(m) - cur.record.pose.p_WC);
    out.depth_current_m = m_C_cur(2);
  }

  // Reprojection consistency (native pixels).
  double sum_sq = 0.0;
  double max_err = 0.0;
  int n_rep = 0;
  NavigationState dummy_nav;  // unused — project via camera frame
  (void)dummy_nav;
  for (std::size_t si : sel) {
    const auto & r = resolved[si];
    const arma::vec::fixed<3> m_C =
      r.record.pose.R_WC.t() * (arma::vec::fixed<3>(m) - r.record.pose.p_WC);
    LandmarkProjection proj;
    if (!project_camera_point(m_C, camera.intrinsics, camera.min_depth_m, proj) ||
        !projection_is_geometrically_valid(proj.status))
    {
      out.status = TriangulationStatus::ExcessiveReprojectionError;
      return out;
    }
    const double du = proj.pixel(0) - r.view.u;
    const double dv = proj.pixel(1) - r.view.v;
    const double err = std::sqrt(du * du + dv * dv);
    sum_sq += err * err;
    max_err = std::max(max_err, err);
    ++n_rep;
  }
  out.reprojection_rmse_px = std::sqrt(sum_sq / std::max(1, n_rep));
  out.max_reprojection_px = max_err;
  if (out.max_reprojection_px > cfg.max_reprojection_error_px) {
    out.status = TriangulationStatus::ExcessiveReprojectionError;
    return out;
  }

  // NAM-QA-A2a V2: navigation-derived epipolar on selected pairs with baseline.
  // Residual is sin(∠(bearing, epipolar plane)); skip when |t| is too small.
  if (cfg.max_epipolar_sin > 0.0) {
    for (std::size_t a = 0; a < sel.size(); ++a) {
      for (std::size_t b = a + 1; b < sel.size(); ++b) {
        const auto & ra = resolved[sel[a]];
        const auto & rb = resolved[sel[b]];
        arma::mat::fixed<3, 3> E;
        double baseline = 0.0;
        if (!essential_from_poses(ra.record.pose, rb.record.pose, E, &baseline)) {
          continue;  // unavailable / degenerate → defer to existing gates
        }
        if (baseline < cfg.min_epipolar_baseline_m) {
          continue;
        }
        const arma::vec::fixed<3> b1_C =
          ra.record.pose.R_WC.t() * ra.bearing_W;
        const arma::vec::fixed<3> b2_C =
          rb.record.pose.R_WC.t() * rb.bearing_W;
        double sin_res = 0.0;
        if (!epipolar_sin_residual(b1_C, b2_C, E, sin_res)) {
          continue;
        }
        if (sin_res > cfg.max_epipolar_sin) {
          out.status = TriangulationStatus::EpipolarInconsistent;
          return out;
        }
      }
    }
  }

  // NAM-QA-A2a V3-lite: anchor–current vs anchor–mid two-view depth consensus.
  if (cfg.max_pair_depth_rel > 0.0 && sel.size() >= 3) {
    const auto & r0 = resolved[sel.front()];
    const auto & rm = resolved[sel[1]];
    const auto & r1 = resolved[sel.back()];
    double d_cur = 0.0;
    double d_mid = 0.0;
    if (two_view_depth_cam1(
          r0.bearing_W, r0.record.pose, r1.bearing_W, r1.record.pose,
          cfg.min_depth_m, cfg.max_depth_m, d_cur) &&
        two_view_depth_cam1(
          r0.bearing_W, r0.record.pose, rm.bearing_W, rm.record.pose,
          cfg.min_depth_m, cfg.max_depth_m, d_mid))
    {
      const double denom = std::max(std::abs(d_cur), 1e-6);
      if (std::abs(d_cur - d_mid) / denom > cfg.max_pair_depth_rel) {
        out.status = TriangulationStatus::PairDepthInconsistent;
        return out;
      }
    }
  }

  out.position_world = arma::vec::fixed<3>(m);
  out.contributing_views = static_cast<int>(sel.size());
  for (std::size_t si : sel) {
    out.used_view_indices.push_back(resolved[si].index);
  }
  out.status = TriangulationStatus::Eligible;
  return out;
}

}  // namespace nam
