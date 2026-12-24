#include "confirmation_evidence.hpp"

#include <algorithm>
#include <cmath>

namespace vmt
{
namespace
{

constexpr double kMinViewDistance = 1e-6;  // [m]
constexpr double kViewpointSpacing = 0.05;  // [m]
constexpr double kTimeTolerance = 1e-9;    // [s]

bool finite(const Vec3d & v)
{
  return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
}

// Zero when a viewing direction is undefined.
double view_angle_deg(const Vec3d & marker, const Vec3d & a, const Vec3d & b)
{
  const Vec3d ua = marker - a;
  const Vec3d ub = marker - b;
  const double na = cv::norm(ua);
  const double nb = cv::norm(ub);
  if (na < kMinViewDistance || nb < kMinViewDistance) {
    return 0.0;
  }
  const double c =
    std::clamp((ua * (1.0 / na)).dot(ub * (1.0 / nb)), -1.0, 1.0);
  return std::acos(c) * 180.0 / CV_PI;
}

}  // namespace

bool validate_confirmation_config(
  const ConfirmationConfig & c, std::string * message)
{
  const char * error = nullptr;
  if (c.min_accepted < 1) {
    error = "confirmation min_accepted must be >= 1";
  } else if (!std::isfinite(c.min_duration_s) || c.min_duration_s < 0.0) {
    error = "confirmation min_duration_s must be finite and >= 0";
  } else if (!std::isfinite(c.fit_clip_px2) || !(c.fit_clip_px2 > 0.0)) {
    error = "confirmation fit_clip_px2 must be finite and > 0";
  } else if (!std::isfinite(c.min_fit_margin_px2) || c.min_fit_margin_px2 < 0.0) {
    error = "confirmation min_fit_margin_px2 must be finite and >= 0";
  } else if (!std::isfinite(c.strong_fit_margin_px2) ||
    !(c.strong_fit_margin_px2 > 0.0) ||
    c.strong_fit_margin_px2 < c.min_fit_margin_px2 ||
    c.strong_fit_margin_px2 > c.fit_clip_px2)
  {
    error = "confirmation strong_fit_margin_px2 must be > 0 and within "
      "[min_fit_margin_px2, fit_clip_px2]";
  } else if (!std::isfinite(c.min_viewpoint_deg) ||
    !(c.min_viewpoint_deg > 0.0) || c.min_viewpoint_deg > 180.0)
  {
    error = "confirmation min_viewpoint_deg must be in (0, 180]";
  }
  if (message != nullptr) {
    *message = error != nullptr ? error : "ok";
  }
  return error == nullptr;
}

void add_fit_pair(
  ConfirmationEvidence & e, double selected_rmse_px,
  double alternative_rmse_px, double clip_px2)
{
  const double d = alternative_rmse_px * alternative_rmse_px -
    selected_rmse_px * selected_rmse_px;
  if (!std::isfinite(d)) {
    return;
  }
  e.fit_margin_sum_px2 += std::clamp(d, -clip_px2, clip_px2);
  ++e.fit_pair_count;
}

void add_viewpoint(
  ConfirmationEvidence & e, const Vec3d & marker, const Vec3d & camera)
{
  if (!finite(marker) || !finite(camera)) {
    return;
  }
  if (!e.has_first_camera) {
    e.first_camera_position = camera;
    e.farthest_camera_position = camera;
    e.last_camera_position = camera;
    e.has_first_camera = true;
    return;
  }
  double farthest = view_angle_deg(
    marker, e.first_camera_position, e.farthest_camera_position);
  if (cv::norm(camera - e.last_camera_position) > kViewpointSpacing) {
    e.last_camera_position = camera;
    const double current =
      view_angle_deg(marker, e.first_camera_position, camera);
    if (current > farthest) {
      farthest = current;
      e.farthest_camera_position = camera;
    }
  }
  e.max_viewpoint_deg = farthest;
}

ConfirmationPath ConfirmationCheck::path() const
{
  if (!eligible) {
    return ConfirmationPath::None;
  }
  if (strong_fit && viewpoint_ok) {
    return ConfirmationPath::StrongFitAndViewpoint;
  }
  return strong_fit ? ConfirmationPath::StrongFit : ConfirmationPath::Viewpoint;
}

std::vector<const char *> ConfirmationCheck::unsatisfied() const
{
  std::vector<const char *> out;
  if (!accepted_ok) {out.push_back("min_accepted");}
  if (!duration_ok) {out.push_back("min_duration");}
  if (!fit_ok) {out.push_back("fit_margin");}
  if (!strong_fit && !viewpoint_ok) {out.push_back("strong_fit_or_viewpoint");}
  return out;
}

ConfirmationCheck check_confirmation(
  const ConfirmationEvidence & e, Timestamp last_accepted_stamp,
  const ConfirmationConfig & c)
{
  ConfirmationCheck r;
  if (e.accepted_count > 0) {
    r.duration_s = static_cast<double>(last_accepted_stamp - e.start_stamp) * 1e-9;
  }
  const double margin = e.mean_fit_margin_px2();
  r.accepted_ok = e.accepted_count >= c.min_accepted;
  r.duration_ok = r.duration_s >= c.min_duration_s - kTimeTolerance;
  r.fit_ok = margin >= c.min_fit_margin_px2;
  r.strong_fit = margin >= c.strong_fit_margin_px2;
  r.viewpoint_ok = e.max_viewpoint_deg >= c.min_viewpoint_deg;
  r.eligible = r.accepted_ok && r.duration_ok && r.fit_ok &&
    (r.strong_fit || r.viewpoint_ok);
  return r;
}

const char * to_string(ConfirmationPath path)
{
  switch (path) {
    case ConfirmationPath::None: return "none";
    case ConfirmationPath::StrongFit: return "strong_fit";
    case ConfirmationPath::Viewpoint: return "viewpoint";
    case ConfirmationPath::StrongFitAndViewpoint: return "strong_fit_and_viewpoint";
    case ConfirmationPath::LegacyCount: return "legacy_count";
  }
  return "unknown";
}

}  // namespace vmt
