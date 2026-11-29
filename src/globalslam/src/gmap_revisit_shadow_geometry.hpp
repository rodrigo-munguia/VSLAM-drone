#ifndef GMAP_REVISIT_SHADOW_GEOMETRY_HPP
#define GMAP_REVISIT_SHADOW_GEOMETRY_HPP

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

#include "gmap_revisit_shadow_log.hpp"
#include "../../common/Vision/vision.hpp"

namespace gmap_revisit_shadow
{

using Vec = arma::vec::fixed<3>;
using Rot = arma::mat::fixed<3, 3>;
inline constexpr double missing = std::numeric_limits<double>::quiet_NaN();
inline constexpr double minimum_depth = 1e-8;
inline constexpr double huber_k = 1.345;
inline constexpr double loss_sigma_px = 1.0;  // nominal sensitivity scale, uncalibrated

struct Pose
{
  Rot R;
  Vec C;
};

struct Pair
{
  LandmarkId id;
  cv::Point2d image;
  Vec xyz;
};

inline std::vector<double> xyz_array(const Vec & value)
{
  return {value[0], value[1], value[2]};
}

inline std::vector<double> rotation(const Rot & value)
{
  std::vector<double> result;
  for (std::size_t row = 0; row < 3; ++row) {
    for (std::size_t col = 0; col < 3; ++col) {
      result.push_back(value(row, col));
    }
  }
  return result;
}

inline void write_pose(std::ostream & out, const Pose & pose)
{
  Object record(out);
  record.put("centre_m", xyz_array(pose.C));
  record.put("nav_to_camera", rotation(pose.R));
}

struct Distribution
{
  double min{missing}, median{missing}, mean{missing}, rms{missing};
  double p25{missing}, p75{missing}, p90{missing}, p95{missing}, max{missing};
};

inline Distribution distribution(std::vector<double> values)
{
  if (values.empty()) { return {}; }
  std::sort(values.begin(), values.end());
  const auto q = [&](double probability) {
      const double index = probability * (values.size() - 1);
      const auto lo = static_cast<std::size_t>(index);
      return values[lo] + (index - lo) * (values[std::min(lo + 1, values.size() - 1)] - values[lo]);
    };
  double sum = 0, square = 0;
  for (double v : values) {
    sum += v;
    square += v * v;
  }
  return {values.front(), q(.5), sum / values.size(), std::sqrt(square / values.size()),
    q(.25), q(.75), q(.90), q(.95), values.back()};
}

inline void write_distribution(std::ostream & out, const Distribution & data)
{
  Object record(out);
  record.put("min", data.min);
  record.put("median", data.median);
  record.put("mean", data.mean);
  record.put("rms", data.rms);
  record.put("p25", data.p25);
  record.put("p75", data.p75);
  record.put("p90", data.p90);
  record.put("p95", data.p95);
  record.put("max", data.max);
}

struct ProjectionCounts
{
  unsigned valid{0}, bad_depth{0}, bad_projection{0}, out_of_image{0};
};

inline std::optional<cv::Point2d> predict(
  const Vec & camera, const CAM & cam, int width, int height, ProjectionCounts & counts)
{
  if (!std::isfinite(camera[2]) || camera[2] <= minimum_depth) {
    ++counts.bad_depth;
    return std::nullopt;
  }
  if (!camera.is_finite()) {
    ++counts.bad_projection;
    return std::nullopt;
  }
  arma::mat::fixed<2, 3> unused;
  const auto raw = Projection_model(camera, 1, false, cam, unused);
  const auto uv = Undistort_a_point(raw, cam, 1);
  if (!std::isfinite(raw.x) || !std::isfinite(raw.y) ||
    !std::isfinite(uv.x) || !std::isfinite(uv.y))
  {
    ++counts.bad_projection;
    return std::nullopt;
  }
  if (width > 0 && height > 0 &&
    (raw.x < 0 || raw.x >= width || raw.y < 0 || raw.y >= height))
  {
    ++counts.out_of_image;
  }
  ++counts.valid;
  return uv;
}

inline double huber(double residual)
{
  const double x = residual / loss_sigma_px;
  return x <= huber_k ? .5 * x * x : huber_k * (x - .5 * huber_k);
}

struct Geometry
{
  std::array<ProjectionCounts, 3> counts{};
  std::array<Distribution, 3> residuals{};
  Distribution shift, paired, depth, fitted_residual;
  double g_total{missing}, g_mean{missing}, g_relative{missing};
  double median_relative{missing}, d_xy{missing}, d_over_depth{missing};
  double harmonic_depth{missing}, orientation_deg{missing};
  double improved{missing}, worsened{missing}, uv_spread_px{missing};
  double fitted_positive_depth_fraction{missing};
  std::size_t common{0}, invalid_uv{0};
};

inline Geometry evaluate(
  const std::vector<Pair> & pairs, const std::array<Pose, 3> & hypotheses,
  const CAM & cam, int width, int height)
{
  Geometry out;
  std::array<std::vector<double>, 3> residuals;
  std::vector<double> shift, change, depths, fitted_errors;
  cv::Point2d uv_sum{};
  double uv_square = 0, inverse_depth = 0, total = 0, original = 0;
  std::size_t n_improved = 0, n_worsened = 0;
  for (const auto & pair : pairs) {
    const auto observation = Undistort_a_point(pair.image, cam, 1);
    std::array<std::optional<cv::Point2d>, 3> uv;
    for (std::size_t i = 0; i < hypotheses.size(); ++i) {
      const auto & h = hypotheses[i];
      uv[i] = predict(h.R * (pair.xyz - h.C), cam, width, height, out.counts[i]);
    }
    if (!std::isfinite(observation.x) || !std::isfinite(observation.y)) {
      ++out.invalid_uv;
      continue;
    }
    if (uv[1]) {
      fitted_errors.push_back(cv::norm(observation - *uv[1]));
      uv_sum += observation;
      uv_square += observation.dot(observation);
    }
    if (!uv[0] || !uv[1] || !uv[2]) { continue; }
    for (std::size_t i = 0; i < uv.size(); ++i) {
      residuals[i].push_back(cv::norm(observation - *uv[i]));
    }
    shift.push_back(cv::norm(*uv[2] - *uv[0]));
    const auto r_g = residuals[0].back(), r_c = residuals[2].back();
    const double gain = r_g - r_c;
    change.push_back(gain);
    n_improved += gain > 1e-10;
    n_worsened += gain < -1e-10;
    original += huber(r_g);
    total += huber(r_g) - huber(r_c);
    const double depth = arma::dot(hypotheses[0].R.row(2), pair.xyz - hypotheses[0].C);
    depths.push_back(depth);
    inverse_depth += 1 / depth;
  }
  const Vec centre_delta = hypotheses[1].C - hypotheses[0].C;
  out.d_xy = std::hypot(centre_delta[0], centre_delta[1]);
  out.orientation_deg = std::acos(std::clamp(.5 * (arma::trace(
    hypotheses[1].R * hypotheses[0].R.t()) - 1), -1.0, 1.0)) * 180 / arma::datum::pi;
  out.common = shift.size();
  if (!fitted_errors.empty()) {
    const auto mean = uv_sum * (1.0 / fitted_errors.size());
    out.uv_spread_px = std::sqrt(std::max(0., uv_square / fitted_errors.size() - mean.dot(mean)));
  }
  if (!pairs.empty()) {
    out.fitted_positive_depth_fraction = 1. - out.counts[1].bad_depth / double(pairs.size());
  }
  out.fitted_residual = distribution(std::move(fitted_errors));
  if (out.common == 0) { return out; }
  for (std::size_t i = 0; i < residuals.size(); ++i) {
    out.residuals[i] = distribution(std::move(residuals[i]));
  }
  out.shift = distribution(std::move(shift));
  out.paired = distribution(std::move(change));
  out.depth = distribution(std::move(depths));
  out.improved = double(n_improved) / out.common;
  out.worsened = double(n_worsened) / out.common;
  out.harmonic_depth = out.common / inverse_depth;
  out.d_over_depth = out.d_xy / out.depth.median;
  out.g_total = total;
  out.g_mean = total / out.common;
  out.g_relative = total / std::max(original, 1e-12);
  out.median_relative = (out.residuals[0].median - out.residuals[2].median) /
    std::max(out.residuals[0].median, 1e-12);
  return out;
}

/** Camera-left infinitesimal rotation (rad), nav centre shift (scaled by median depth). */
inline arma::mat pose_jacobian(const Vec & v, const Rot & R, const CAM & cam, double depth)
{
  const double x = v[0], y = v[1], z = v[2];
  const arma::mat p = {{cam.fc[0]/z, 0, -cam.fc[0]*x/(z*z)},
    {0, cam.fc[1]/z, -cam.fc[1]*y/(z*z)}};
  const arma::mat skew = {{0, -z, y}, {z, 0, -x}, {-y, x, 0}};
  return arma::join_rows(-p * skew, -depth * p * R);
}

struct Conditioning
{
  std::string status{"unavailable"};
  int rank{0};
  std::vector<double> singular, weakest, translation_fixed, translation_free;
  double depth_m{missing}, condition{missing};
  std::size_t n{0};
};

inline Conditioning condition(const std::vector<Pair> & pairs, const Pose & fit, const CAM & cam)
{
  Conditioning result;
  if (cam.alpha_c != 0 || cam.distortions[0] != 0 || cam.distortions[1] != 0) {
    result.status = "jacobian_domain_not_validated";
    return result;
  }
  constexpr std::size_t max_pairs = 512;
  if (pairs.size() > max_pairs) {
    result.status = "conditioning_pair_limit";
    return result;
  }
  std::vector<Vec> cameras;
  std::vector<double> depths;
  for (const auto & pair : pairs) {
    const Vec v = fit.R * (pair.xyz - fit.C);
    if (v.is_finite() && v[2] > minimum_depth &&
      std::isfinite(pair.image.x) && std::isfinite(pair.image.y))
    {
      cameras.push_back(v);
      depths.push_back(v[2]);
    }
  }
  result.n = cameras.size();
  if (cameras.size() < 3) { return result; }
  result.depth_m = distribution(std::move(depths)).median;
  arma::mat j(2 * cameras.size(), 6);
  for (std::size_t i = 0; i < cameras.size(); ++i) {
    j.rows(2*i, 2*i+1) = pose_jacobian(cameras[i], fit.R, cam, result.depth_m);
  }
  if (!j.is_finite()) { return result; }
  arma::mat u, v;
  arma::vec s;
  if (!arma::svd_econ(u, s, v, j)) { return result; }
  const double floor = s[0] * 1e-8;
  result.rank = arma::accu(s > floor);
  result.singular = arma::conv_to<std::vector<double>>::from(s);
  result.weakest = arma::conv_to<std::vector<double>>::from(v.col(5));
  result.status = result.rank == 6 ? "available" : "rank_deficient";
  if (result.rank == 6) { result.condition = s[0] / s[5]; }

  const arma::mat jt = j.cols(3, 5);
  arma::vec fixed, coupled;
  if (arma::svd(fixed, jt) && arma::svd_econ(u, s, v, j.cols(0, 2))) {
    const arma::uvec rank = arma::find(s > s[0] * 1e-8);
    const arma::mat basis = u.cols(rank);
    if (arma::svd(coupled, jt - basis * (basis.t() * jt))) {
      result.translation_fixed = arma::conv_to<std::vector<double>>::from(fixed);
      result.translation_free = arma::conv_to<std::vector<double>>::from(coupled);
    }
  }
  return result;
}

}  // namespace gmap_revisit_shadow

#endif
