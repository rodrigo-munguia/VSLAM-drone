#ifndef VMT_PNP_POSE_HPP
#define VMT_PNP_POSE_HPP

// Native camera-relative PnP pose candidates (VMT-IMPL-A3a).
//
// Convention:  p_C = Rodrigues(rvec) * p_A + tvec
//   A = marker-local frame (centre, +Z out of face)
//   C = camera optical frame
//   tvec = marker centre in C (same physical units as marker geometry)
//
// No quaternion conversion at this boundary.

#include <opencv2/core.hpp>

#include <string>
#include <vector>

namespace vmt
{

enum class PoseRejectReason
{
  None = 0,
  NonFiniteCorners,
  DegenerateQuad,
  SolverFailure,
  NonFinitePose,
  NegativeOrNonPositiveDepth,
  NonFiniteReprojection,
  ExcessiveReprojectionError,
  InsufficientProjectedSize,
};

enum class LocalizeStatus
{
  Ok = 0,                 // ≥1 geometrically valid candidate retained
  InvalidObservation,
  InvalidCalibration,
  InvalidMarkerSize,
  NoValidCandidates,      // solver ran; no candidate passed validation
  SolverFailure,
};

struct PoseCandidate
{
  cv::Vec3d rvec = cv::Vec3d(0, 0, 0);
  cv::Vec3d tvec = cv::Vec3d(0, 0, 0);

  // Explicit per-corner Euclidean RMSE (pixels):
  //   sqrt( sum_j ||u_obs,j - u_proj,j||^2 / 4 )
  double reprojection_rmse = 0.0;

  // Mean length of the four observed image edges (pixels).
  double projected_size_px = 0.0;

  bool geometrically_valid = false;
  PoseRejectReason reject_reason = PoseRejectReason::None;
};

struct MarkerPoseResult
{
  int marker_id = -1;
  LocalizeStatus status = LocalizeStatus::SolverFailure;
  std::string message;

  // All IPPE candidates returned by OpenCV after independent validation.
  // Invalid candidates remain present with geometrically_valid == false.
  std::vector<PoseCandidate> candidates;

  // Index of the valid candidate with lowest reprojection_rmse, or -1.
  // Preference does not discard other valid candidates.
  int preferred_valid_index = -1;
};

inline int count_valid_candidates(const MarkerPoseResult & result)
{
  int n = 0;
  for (const PoseCandidate & c : result.candidates) {
    if (c.geometrically_valid) {
      ++n;
    }
  }
  return n;
}

}  // namespace vmt

#endif  // VMT_PNP_POSE_HPP
