#include "progressive_init.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <unordered_set>

namespace nam
{
namespace
{

bool positive_finite(double x) { return std::isfinite(x) && x > 0.0; }
bool nonnegative(double x) { return std::isfinite(x) && x >= 0.0; }

// Camera center and unit world bearing of one view.
bool view_ray(
  const TriangulationView & view, const CameraPoseHistory & poses,
  const CameraModelConfig & camera, arma::vec::fixed<3> & center,
  arma::vec::fixed<3> & bearing)
{
  const auto rec = poses.find(view.acquisition_stamp);
  if (!rec.has_value() ||
      rec->calibration_generation != view.calibration_generation ||
      !world_bearing_from_pixel(view.u, view.v, rec->pose, camera, bearing))
  {
    return false;
  }
  center = rec->pose.p_WC;
  return center.is_finite() && bearing.is_finite();
}

double unit_angle(const arma::vec::fixed<3> & a, const arma::vec::fixed<3> & b)
{
  return std::acos(std::clamp(arma::dot(a, b), -1.0, 1.0));
}

}  // namespace

bool ProgressiveInitConfig::is_valid() const
{
  // The first sample never promotes, so fewer than two estimates is meaningless.
  return min_valid_estimates >= 2 && nonnegative(min_filter_span_s) &&
         positive_finite(parallax_tau_s) && positive_finite(depth_tau_s) &&
         nonnegative(min_filtered_parallax_rad) &&
         positive_finite(max_rel_depth_deviation) &&
         nonnegative(min_new_baseline_m) && nonnegative(min_new_parallax_rad) &&
         positive_finite(max_rel_depth_uncertainty) &&
         positive_finite(sigma_depth_m) && positive_finite(parallax_sin_floor) &&
         positive_finite(min_depth_m) && std::isfinite(max_depth_m) &&
         max_depth_m > min_depth_m;
}

void ProgressiveInitBank::prune_to_active(
  const std::vector<visual::TrackId> & active)
{
  const std::unordered_set<visual::TrackId> keep(active.begin(), active.end());
  for (auto it = records_.begin(); it != records_.end();) {
    it = keep.count(it->first) != 0 ? std::next(it) : records_.erase(it);
  }
}

const ProgressiveInitRecord * ProgressiveInitBank::find(visual::TrackId id) const
{
  const auto it = records_.find(id);
  return it == records_.end() ? nullptr : &it->second;
}

ProgressiveInitStatus ProgressiveInitBank::reject_sample(
  visual::TrackId id, ProgressiveInitRecord * out_rec)
{
  const auto it = records_.find(id);
  if (it != records_.end()) {
    ++it->second.consecutive_invalid;
    if (out_rec != nullptr) {
      *out_rec = it->second;
    }
    if (it->second.consecutive_invalid >= kMaxConsecutiveInvalid) {
      records_.erase(it);
    }
  }
  return ProgressiveInitStatus::RejectedInvalid;
}

ProgressiveInitStatus ProgressiveInitBank::evaluate(
  const ProgressiveInitRecord & rec, arma::vec::fixed<3> & m_birth) const
{
  double span_s = 0.0;
  if (rec.valid_count < config_.min_valid_estimates ||
      !timestamp_delta_seconds(rec.last_valid, rec.first_valid, span_s) ||
      span_s < config_.min_filter_span_s)
  {
    return ProgressiveInitStatus::Accumulating;
  }
  if (rec.alpha_f < config_.min_filtered_parallax_rad) {
    return ProgressiveInitStatus::RejectedInsufficient;
  }
  if (rec.rel_dev_f > config_.max_rel_depth_deviation) {
    return ProgressiveInitStatus::RejectedUnstable;
  }
  m_birth = rec.c_a + rec.rho_f * rec.d_a;
  if (rec.rho_f < config_.min_depth_m || rec.rho_f > config_.max_depth_m ||
      !m_birth.is_finite())
  {
    return ProgressiveInitStatus::RejectedInvalid;
  }
  const double sig_d = config_.sigma_depth_m /
                       std::max(std::sin(rec.alpha_f), config_.parallax_sin_floor);
  if (sig_d / rec.rho_f > config_.max_rel_depth_uncertainty) {
    return ProgressiveInitStatus::RejectedInsufficient;
  }
  return ProgressiveInitStatus::Ready;
}

ProgressiveInitStatus ProgressiveInitBank::update(
  visual::TrackId id,
  const TriangulationResult & tri,
  const CameraPoseHistory & poses,
  const CameraModelConfig & camera,
  const std::vector<TriangulationView> & views,
  Timestamp now,
  arma::vec::fixed<3> * out_m_birth,
  ProgressiveInitRecord * out_rec)
{
  if (tri.status != TriangulationStatus::Eligible ||
      !tri.position_world.is_finite() || !positive_finite(tri.parallax_rad) ||
      !positive_finite(tri.depth_current_m) || !timestamp_in_domain(now) ||
      tri.used_view_indices.empty() ||
      tri.used_view_indices.front() >= views.size() ||
      tri.used_view_indices.back() >= views.size())
  {
    return reject_sample(id, out_rec);
  }
  const TriangulationView & first = views[tri.used_view_indices.front()];
  const TriangulationView & current = views[tri.used_view_indices.back()];
  arma::vec::fixed<3> c_cur;
  arma::vec::fixed<3> d_cur;
  if (!view_ray(current, poses, camera, c_cur, d_cur)) {
    return reject_sample(id, out_rec);
  }

  auto it = records_.find(id);
  const bool is_new = it == records_.end();
  ProgressiveInitRecord rec;
  if (is_new) {
    rec.track_id = id;
    rec.anchor_stamp = first.acquisition_stamp;
    rec.u_a = first.u;
    rec.v_a = first.v;
    rec.cal_gen = first.calibration_generation;
    if (!view_ray(first, poses, camera, rec.c_a, rec.d_a)) {
      return ProgressiveInitStatus::RejectedInvalid;
    }
  } else {
    rec = it->second;
  }

  const double rho_raw = arma::dot(rec.d_a, tri.position_world - rec.c_a);
  double dt = 0.0;
  if (!positive_finite(rho_raw) || current.calibration_generation != rec.cal_gen ||
      (!is_new && !timestamp_delta_seconds(now, rec.last_valid, dt)))
  {
    return reject_sample(id, out_rec);
  }
  rec.consecutive_invalid = 0;

  const double baseline = arma::norm(c_cur - rec.c_a);
  const double parallax = unit_angle(rec.d_a, d_cur);
  bool accept = true;
  if (is_new) {
    rec.initialized = true;
    rec.first_valid = now;
    rec.alpha_f = tri.parallax_rad;
    rec.rho_f = rho_raw;
  } else if (
    dt > 0.0 &&
    (baseline - rec.last_baseline_m >= config_.min_new_baseline_m ||
     parallax - rec.last_parallax_rad >= config_.min_new_parallax_rad))
  {
    const double beta_alpha = 1.0 - std::exp(-dt / config_.parallax_tau_s);
    const double beta_rho = 1.0 - std::exp(-dt / config_.depth_tau_s);
    // Deviation from the estimate before it absorbs this sample.
    const double rel_dev = std::abs(rho_raw - rec.rho_f) / rec.rho_f;
    rec.alpha_f += beta_alpha * (tri.parallax_rad - rec.alpha_f);
    rec.rho_f += beta_rho * (rho_raw - rec.rho_f);
    rec.rel_dev_f += beta_rho * (rel_dev - rec.rel_dev_f);
  } else {
    accept = false;
  }
  if (accept) {
    ++rec.valid_count;
    rec.last_valid = now;
    rec.last_baseline_m = baseline;
    rec.last_parallax_rad = parallax;
    rec.last_rho_raw = rho_raw;
    rec.last_alpha_raw = tri.parallax_rad;
    rec.last_m_tri = tri.position_world;
  }
  records_[id] = rec;

  arma::vec::fixed<3> m_birth;
  const ProgressiveInitStatus status = evaluate(rec, m_birth);
  if (status == ProgressiveInitStatus::Ready && out_m_birth != nullptr) {
    *out_m_birth = m_birth;
  }
  if (out_rec != nullptr) {
    *out_rec = rec;
  }
  return status;
}

}  // namespace nam
