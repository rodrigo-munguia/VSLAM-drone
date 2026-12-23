#ifndef VMT_CANDIDATE_SELECTOR_HPP
#define VMT_CANDIDATE_SELECTOR_HPP

// Planar ambiguity diagnostics and candidate ranking (VMT-IMPL-A6b).
// Production selection does not use ground truth.

#include "direct_pose_ekf.hpp"
#include "pose_candidate_set.hpp"

#include <string>
#include <vector>

namespace vmt
{

class CandidateSelector
{
public:
  explicit CandidateSelector(const CandidateSelectionConfig & config = {});

  void set_config(const CandidateSelectionConfig & config);
  const CandidateSelectionConfig & config() const { return config_; }

  // Geometric usability + ambiguity among usable candidates.
  AmbiguityDiagnostics characterize(
    const PoseCandidateSet & set,
    std::vector<RankedCandidate> & ranked_out) const;

  // Fill geometric reject / usable; does not evaluate against a track.
  void classify_geometry(
    const PoseCandidateSet & set,
    std::vector<RankedCandidate> & ranked_out) const;

  // Evaluate usable candidates against an already stamp-aligned EKF (non-mutating).
  bool evaluate_against_track(
    const DirectPoseEkf & ekf,
    const PoseCandidateSet & set,
    std::vector<RankedCandidate> & ranked_inout,
    std::string * message = nullptr) const;

  // Rank usable (+ optionally only admissible) candidates. Returns set_index
  // of winner or -1. Deterministic ties: lower candidate_index, then set_index.
  int select_best(
    const std::vector<RankedCandidate> & ranked,
    CandidateRankingMode mode,
    bool require_admissible,
    std::string * message = nullptr) const;

  // log(det(S)) via eigenvalues of symmetrized S; false if non-SPD / nonfinite.
  static bool log_determinant_spd(
    const cv::Matx66d & S, double & log_det_out);

  // Inflate measurement covariance for ambiguous init: R + G diag(sp,sθ) Gᵀ,
  // then JN-normalize. Distinguishes local R from inflated P0.
  static bool inflate_init_covariance(
    const Quatd & q,
    const cv::Matx<double, 7, 7> & R_in,
    double s_p,
    double s_theta,
    cv::Matx<double, 7, 7> & P0_out);

  // Geodesic orientation [rad] with sign equivalence.
  static bool orientation_separation_rad(
    const Quatd & a, const Quatd & b, double & rad_out);

private:
  CandidateSelectionConfig config_;
};

}  // namespace vmt

#endif  // VMT_CANDIDATE_SELECTOR_HPP
