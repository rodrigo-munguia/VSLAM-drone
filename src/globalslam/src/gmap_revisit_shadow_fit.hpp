#ifndef GMAP_REVISIT_SHADOW_FIT_HPP
#define GMAP_REVISIT_SHADOW_FIT_HPP

#include "cloop_visual_pnp.hpp"
#include "gmap_revisit_shadow_log.hpp"

namespace gmap_revisit_shadow
{

inline std::atomic<uint64_t> next_fit_attempt{1};
using globalslam::cloop_visual_pnp::SolveAcceptResult;

inline gmap_loop::VisualFit fit_info(const SolveAcceptResult & solved, std::size_t input)
{
  return {solved.R_cv, input, static_cast<std::size_t>(solved.ransac_count),
    static_cast<std::size_t>(solved.n_inliers), solved.mean_reprojection_error};
}

inline void write_gate(Object & record, const SolveAcceptResult & solved,
  std::size_t input, const KEYFRAME & seed, double global_limit, double reproj_limit)
{
  const auto as_array = [](const arma::vec::fixed<3> & v) {
      return std::vector<double>{v[0], v[1], v[2]};
    };
  record.put("seed_centre_m", as_array(seed.t_c2n));
  record.put("fitted_centre_m", solved.ransac_count ? as_array(solved.C_nav) : std::vector<double>{});
  record.put("px_limit", reproj_limit);
  record.put("mean_px", solved.gates_evaluated ?
    std::optional<double>{solved.mean_reprojection_error} : std::nullopt);
  record.put("global_xy_limit_m", global_limit);
  record.put("radius_m", seed.radius_uncertainty);
  record.put("effective_limit_m", seed.radius_uncertainty + global_limit);
  record.put("xy_discrepancy_m", solved.ransac_count ?
    std::optional<double>{solved.d_xy} : std::nullopt);
  record.put("gates_evaluated", solved.gates_evaluated);
  record.put("magnitude_pass", solved.gates_evaluated ?
    std::optional<bool>{solved.d_xy < seed.radius_uncertainty + global_limit} : std::nullopt);
  record.put("magnitude_only_failure", solved.gates_evaluated ?
    std::optional<bool>{solved.mean_reprojection_error < reproj_limit && !solved.accepted} :
    std::nullopt);
  record.put("accepted", solved.accepted);
  record.put("reason", solved.reject_reason);
  record.put("input_count", input);
  record.put("ransac_count", solved.ransac_count);
  record.put("scored_count", solved.n_inliers);
}

}  // namespace gmap_revisit_shadow

#endif
