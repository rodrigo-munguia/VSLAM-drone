#include "visual/mapped_recovery.hpp"

#include "timestamp.hpp"
#include "visual/feature_detector.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

namespace nam
{
namespace visual
{
namespace
{

bool point_in_target_exclusion(
  const ExclusionMask & target,
  double u,
  double v,
  int margin_px)
{
  if (!target.present || target.mask.empty()) {
    return false;
  }
  const int x = static_cast<int>(std::lround(u));
  const int y = static_cast<int>(std::lround(v));
  const int m = std::max(0, margin_px);
  for (int dy = -m; dy <= m; ++dy) {
    for (int dx = -m; dx <= m; ++dx) {
      const int xx = x + dx;
      const int yy = y + dy;
      if (xx < 0 || yy < 0 || xx >= target.mask.cols || yy >= target.mask.rows) {
        continue;
      }
      // Exclusion convention: 0 = exclude.
      if (target.mask.at<uchar>(yy, xx) == 0) {
        return true;
      }
    }
  }
  return false;
}

bool claimed_by_active_mapped(
  const CandidateTrackRegistry & registry,
  double u,
  double v,
  double tol_px)
{
  for (const MappedTrack * mt : registry.active_mapped_tracks()) {
    if (mt == nullptr) {
      continue;
    }
    const double du = mt->u - u;
    const double dv = mt->v - v;
    if (du * du + dv * dv <= tol_px * tol_px) {
      return true;
    }
  }
  return false;
}

}  // namespace

const char * to_string(RecoveryRejectReason r)
{
  switch (r) {
    case RecoveryRejectReason::None: return "None";
    case RecoveryRejectReason::Disabled: return "Disabled";
    case RecoveryRejectReason::MissingDescriptor: return "MissingDescriptor";
    case RecoveryRejectReason::MissingPrior: return "MissingPrior";
    case RecoveryRejectReason::InvalidProjection: return "InvalidProjection";
    case RecoveryRejectReason::ExcessiveUncertainty: return "ExcessiveUncertainty";
    case RecoveryRejectReason::TargetMask: return "TargetMask";
    case RecoveryRejectReason::InvalidTargetMask: return "InvalidTargetMask";
    case RecoveryRejectReason::EmptySearchRegion: return "EmptySearchRegion";
    case RecoveryRejectReason::SearchTruncatedDeferred: return "SearchTruncatedDeferred";
    case RecoveryRejectReason::NoCandidates: return "NoCandidates";
    case RecoveryRejectReason::DescriptorRejected: return "DescriptorRejected";
    case RecoveryRejectReason::AmbiguousDescriptor: return "AmbiguousDescriptor";
    case RecoveryRejectReason::GeometricRejected: return "GeometricRejected";
    case RecoveryRejectReason::AssociationConflict: return "AssociationConflict";
    case RecoveryRejectReason::CandidateTrackConflict: return "CandidateTrackConflict";
    case RecoveryRejectReason::AlreadyClaimed: return "AlreadyClaimed";
    case RecoveryRejectReason::BudgetExhausted: return "BudgetExhausted";
    case RecoveryRejectReason::Cooldown: return "Cooldown";
    case RecoveryRejectReason::SchedulingDeferred: return "SchedulingDeferred";
    case RecoveryRejectReason::LandmarkRemoved: return "LandmarkRemoved";
  }
  return "Unknown";
}

SearchRegion build_recovery_search_region(
  double predicted_u,
  double predicted_v,
  const arma::mat::fixed<2, 2> & S,
  const MappedRecoveryConfig & cfg,
  int image_width,
  int image_height)
{
  SearchRegion r;
  if (!std::isfinite(predicted_u) || !std::isfinite(predicted_v) ||
      image_width <= 0 || image_height <= 0 || !cfg.is_valid())
  {
    return r;
  }
  // Ellipse AABB from χ² gate: scale = sqrt(γ * λ_max) roughly; use
  // axis half-lengths from eigenvalues of S under nis threshold.
  arma::vec eigval;
  arma::mat eigvec;
  arma::mat Ssym = 0.5 * (S + S.t());
  if (!arma::eig_sym(eigval, eigvec, Ssym) || eigval.n_elem < 2) {
    return r;
  }
  const double g = cfg.Recovery_nis_threshold;
  const double a = std::sqrt(std::max(0.0, g * eigval(1)));
  const double b = std::sqrt(std::max(0.0, g * eigval(0)));
  double radius = std::max(a, b);
  if (radius > cfg.Recovery_max_uncertainty_radius_px) {
    r.deferred_excessive = true;
    r.radius_px = radius;
    return r;
  }
  radius = std::clamp(
    radius, cfg.Recovery_min_search_radius_px, cfg.Recovery_max_search_radius_px);
  if (std::max(a, b) > cfg.Recovery_max_search_radius_px + 1e-9) {
    r.truncated = true;
  }

  // Do not clamp invalid predicted centers into the image.
  if (predicted_u < 0.0 || predicted_v < 0.0 ||
      predicted_u >= static_cast<double>(image_width) ||
      predicted_v >= static_cast<double>(image_height))
  {
    return r;
  }

  r.u0 = predicted_u - radius;
  r.v0 = predicted_v - radius;
  r.u1 = predicted_u + radius;
  r.v1 = predicted_v + radius;
  // Clip box to image; note truncation if clipped.
  const double cu0 = std::max(0.0, r.u0);
  const double cv0 = std::max(0.0, r.v0);
  const double cu1 = std::min(static_cast<double>(image_width), r.u1);
  const double cv1 = std::min(static_cast<double>(image_height), r.v1);
  if (cu1 <= cu0 || cv1 <= cv0) {
    return r;
  }
  if (cu0 > r.u0 || cv0 > r.v0 || cu1 < r.u1 || cv1 < r.v1) {
    r.truncated = true;
  }
  r.u0 = cu0;
  r.v0 = cv0;
  r.u1 = cu1;
  r.v1 = cv1;
  r.radius_px = radius;
  r.valid = true;
  return r;
}

RecoveryBatchResult recover_lost_mapped_landmarks(
  const CameraFrame & frame,
  const CameraPriorResult & prior,
  const CameraModelConfig & calibration,
  const MappedProjectionBatch & projections,
  const arma::mat & P_camera,
  const std::vector<LandmarkId> & landmark_ids,
  const std::vector<arma::vec::fixed<3>> & landmark_means,
  const std::unordered_map<LandmarkId, std::size_t> & landmark_state_index0_by_id,
  const ExclusionMask & target_exclusion,
  const LandmarkDescriptorStore & descriptors,
  CandidateTrackRegistry & registry,
  const MappedRecoveryConfig & cfg,
  const VisualMeasurementFileConfig & meas_cfg,
  std::unordered_map<LandmarkId, Timestamp> & last_attempt_stamp)
{
  RecoveryBatchResult out;
  const auto t0 = std::chrono::steady_clock::now();

  if (!cfg.Recovery_enable || !cfg.is_valid()) {
    out.diagnostics.recovery_time_s = 0.0;
    return out;
  }
  if (!prior.ok() || !prior.has_augmented_covariance) {
    return out;
  }

  // Target mask: if present but invalid dimensions, suspend recovery.
  if (target_exclusion.present) {
    if (target_exclusion.mask.empty() ||
        target_exclusion.mask.cols != frame.gray.cols ||
        target_exclusion.mask.rows != frame.gray.rows ||
        target_exclusion.calibration_generation != frame.calibration_generation)
    {
      RecoveryAttemptResult a;
      a.reject = RecoveryRejectReason::InvalidTargetMask;
      out.attempts.push_back(a);
      out.diagnostics.rejected_target++;
      const auto t1 = std::chrono::steady_clock::now();
      out.diagnostics.recovery_time_s =
        std::chrono::duration<double>(t1 - t0).count();
      return out;
    }
  }

  std::unordered_map<LandmarkId, const MappedLandmarkProjection *> by_lm;
  for (const auto & p : projections.projections) {
    by_lm[p.landmark_id] = &p;
  }

  struct Candidate {
    LandmarkId id;
    const MappedTrack * track;
    const MappedLandmarkProjection * proj;
  };
  std::vector<Candidate> eligible;
  for (const MappedTrack * mt : registry.lost_mapped_tracks()) {
    if (mt == nullptr) {
      continue;
    }
    ++out.diagnostics.eligible;
    if (!descriptors.has_usable(mt->landmark_id)) {
      continue;
    }
    auto pit = by_lm.find(mt->landmark_id);
    if (pit == by_lm.end() || pit->second == nullptr) {
      continue;
    }
    const auto * proj = pit->second;
    if (proj->visibility != MappedVisibility::ValidInsideImage) {
      continue;
    }
    // Cooldown.
    auto lit = last_attempt_stamp.find(mt->landmark_id);
    if (lit != last_attempt_stamp.end()) {
      double dt = 0.0;
      if (timestamp_delta_seconds(frame.acquisition_stamp, lit->second, dt) &&
          dt < cfg.Recovery_retry_interval_s)
      {
        ++out.diagnostics.deferred_cooldown;
        continue;
      }
    }
    eligible.push_back({mt->landmark_id, mt, proj});
  }

  // Deterministic schedule: ascending LandmarkId, then lost_sequence.
  std::sort(eligible.begin(), eligible.end(),
    [](const Candidate & a, const Candidate & b) {
      if (a.id != b.id) {
        return a.id < b.id;
      }
      return a.track->lost_sequence < b.track->lost_sequence;
    });

  const std::size_t budget =
    static_cast<std::size_t>(cfg.Recovery_max_landmarks_per_frame);
  if (eligible.size() > budget) {
    out.diagnostics.deferred_budget += (eligible.size() - budget);
    eligible.resize(budget);
  }
  out.diagnostics.scheduled = eligible.size();

  arma::mat R_uv = arma::eye(2, 2) * (meas_cfg.Sigma_cam_uv * meas_cfg.Sigma_cam_uv);

  // One-to-one: features claimed this batch.
  std::vector<bool> feature_claimed;

  DescriptorExtractorConfig dext;
  dext.border_margin_px = cfg.Recovery_descriptor_border_margin_px;

  for (const Candidate & c : eligible) {
    RecoveryAttemptResult attempt;
    attempt.landmark_id = c.id;
    attempt.track_id = c.track->id;
    attempt.predicted_u = c.proj->u;
    attempt.predicted_v = c.proj->v;
    last_attempt_stamp[c.id] = frame.acquisition_stamp;
    ++out.diagnostics.attempted;

    // Target protection before expensive uncertainty / search (mandatory).
    if (point_in_target_exclusion(
          target_exclusion, c.proj->u, c.proj->v,
          cfg.Recovery_target_support_margin_px))
    {
      attempt.reject = RecoveryRejectReason::TargetMask;
      ++out.diagnostics.rejected_target;
      out.attempts.push_back(attempt);
      continue;
    }

    auto idx_it = landmark_state_index0_by_id.find(c.id);
    if (idx_it == landmark_state_index0_by_id.end()) {
      attempt.reject = RecoveryRejectReason::LandmarkRemoved;
      out.attempts.push_back(attempt);
      continue;
    }

    // Find landmark mean.
    arma::vec::fixed<3> m_W;
    bool found_mean = false;
    for (std::size_t i = 0; i < landmark_ids.size(); ++i) {
      if (landmark_ids[i] == c.id && i < landmark_means.size()) {
        m_W = landmark_means[i];
        found_mean = true;
        break;
      }
    }
    if (!found_mean) {
      attempt.reject = RecoveryRejectReason::LandmarkRemoved;
      out.attempts.push_back(attempt);
      continue;
    }

    auto unc = compute_landmark_projection_uncertainty(
      c.id, prior.nav, m_W, calibration, P_camera, idx_it->second, R_uv);
    if (!unc.ok() || !unc.has_innovation_covariance) {
      attempt.reject = RecoveryRejectReason::ExcessiveUncertainty;
      out.attempts.push_back(attempt);
      continue;
    }

    SearchRegion region = build_recovery_search_region(
      c.proj->u, c.proj->v, unc.S, cfg, frame.gray.cols, frame.gray.rows);
    if (region.deferred_excessive) {
      attempt.reject = RecoveryRejectReason::ExcessiveUncertainty;
      attempt.search_radius_px = region.radius_px;
      out.attempts.push_back(attempt);
      continue;
    }
    if (!region.valid) {
      attempt.reject = RecoveryRejectReason::EmptySearchRegion;
      out.attempts.push_back(attempt);
      continue;
    }
    attempt.search_radius_px = region.radius_px;
    attempt.search_truncated = region.truncated;
    if (region.truncated) {
      ++out.diagnostics.search_truncated;
    }

    // Local GFTT in search ROI.
    cv::Rect roi(
      static_cast<int>(std::floor(region.u0)),
      static_cast<int>(std::floor(region.v0)),
      std::max(1, static_cast<int>(std::ceil(region.u1 - region.u0))),
      std::max(1, static_cast<int>(std::ceil(region.v1 - region.v0))));
    roi &= cv::Rect(0, 0, frame.gray.cols, frame.gray.rows);
    if (roi.width < 3 || roi.height < 3) {
      attempt.reject = RecoveryRejectReason::EmptySearchRegion;
      out.attempts.push_back(attempt);
      continue;
    }

    cv::Mat roi_img = frame.gray(roi);
    std::vector<cv::Point2f> corners;
    cv::goodFeaturesToTrack(
      roi_img, corners, cfg.Recovery_max_candidates_per_region,
      0.01, 3.0);
    if (corners.empty()) {
      attempt.reject = RecoveryRejectReason::NoCandidates;
      out.attempts.push_back(attempt);
      continue;
    }

    std::vector<SuppliedKeypoint> req;
    req.reserve(corners.size());
    for (std::size_t i = 0; i < corners.size(); ++i) {
      SuppliedKeypoint sk;
      sk.u = static_cast<double>(corners[i].x + roi.x);
      sk.v = static_cast<double>(corners[i].y + roi.y);
      sk.tag = static_cast<std::uint64_t>(i);
      // Geometric prefilter: Mahalanobis gate.
      arma::vec::fixed<2> resid({sk.u - c.proj->u, sk.v - c.proj->v});
      double d2 = 0.0;
      if (!mahalanobis_distance_squared(resid, unc.S, d2) ||
          d2 > cfg.Recovery_nis_threshold)
      {
        continue;
      }
      if (point_in_target_exclusion(
            target_exclusion, sk.u, sk.v, cfg.Recovery_target_support_margin_px))
      {
        continue;
      }
      req.push_back(sk);
    }
    if (req.empty()) {
      attempt.reject = RecoveryRejectReason::NoCandidates;
      ++out.diagnostics.rejected_geometry;
      out.attempts.push_back(attempt);
      continue;
    }

    auto extracted = extract_orb_at_locations(frame.gray, req, dext);
    auto ref = descriptors.get(c.id);
    if (!ref.has_value() || !ref->usable()) {
      attempt.reject = RecoveryRejectReason::MissingDescriptor;
      out.attempts.push_back(attempt);
      continue;
    }

    int best_d = std::numeric_limits<int>::max();
    int second_d = std::numeric_limits<int>::max();
    int best_i = -1;
    for (std::size_t i = 0; i < extracted.descriptors.size(); ++i) {
      const auto & ed = extracted.descriptors[i];
      if (!ed.valid) {
        continue;
      }
      const int d = hamming_distance(ref->bytes, ed.bytes);
      if (d < best_d) {
        second_d = best_d;
        best_d = d;
        best_i = static_cast<int>(i);
      } else if (d < second_d) {
        second_d = d;
      }
    }
    attempt.descriptor_distance = (best_i >= 0) ? best_d : -1;
    attempt.second_best_distance =
      (second_d < std::numeric_limits<int>::max()) ? second_d : -1;

    if (best_i < 0) {
      attempt.reject = RecoveryRejectReason::NoCandidates;
      out.attempts.push_back(attempt);
      continue;
    }
    if (best_d > cfg.Recovery_descriptor_max_distance) {
      attempt.reject = RecoveryRejectReason::DescriptorRejected;
      ++out.diagnostics.rejected_descriptor;
      out.attempts.push_back(attempt);
      continue;
    }
    // Ambiguity: ratio test only when second-best exists.
    if (attempt.second_best_distance >= 0) {
      if (best_d > static_cast<int>(
            cfg.Recovery_descriptor_ratio *
            static_cast<double>(attempt.second_best_distance)))
      {
        attempt.reject = RecoveryRejectReason::AmbiguousDescriptor;
        ++out.diagnostics.rejected_ambiguity;
        out.attempts.push_back(attempt);
        continue;
      }
    }
    // Conservative single-candidate policy: accept if absolute threshold passed.

    const auto & best = extracted.descriptors[static_cast<std::size_t>(best_i)];
    arma::vec::fixed<2> resid({best.u - c.proj->u, best.v - c.proj->v});
    double d2 = 0.0;
    if (!mahalanobis_distance_squared(resid, unc.S, d2) ||
        d2 > cfg.Recovery_nis_threshold)
    {
      attempt.reject = RecoveryRejectReason::GeometricRejected;
      ++out.diagnostics.rejected_geometry;
      out.attempts.push_back(attempt);
      continue;
    }
    attempt.mahalanobis_d2 = d2;
    attempt.residual_u = resid(0);
    attempt.residual_v = resid(1);

    // Already claimed by active mapped observation.
    if (claimed_by_active_mapped(registry, best.u, best.v, 2.0)) {
      attempt.reject = RecoveryRejectReason::AlreadyClaimed;
      out.attempts.push_back(attempt);
      continue;
    }

    // Candidate-track conflict: reject (conservative — do not steal).
    bool cand_conflict = false;
    for (const CandidateTrack * ct : registry.active_tracks()) {
      if (ct == nullptr) {
        continue;
      }
      const double du = ct->u - best.u;
      const double dv = ct->v - best.v;
      if (du * du + dv * dv <= 4.0) {
        cand_conflict = true;
        break;
      }
    }
    if (cand_conflict) {
      attempt.reject = RecoveryRejectReason::CandidateTrackConflict;
      out.attempts.push_back(attempt);
      continue;
    }

    // One-to-one within batch: reject if another recovery already took this pixel.
    bool batch_conflict = false;
    for (const auto & prev : out.attempts) {
      if (prev.status == RecoveryAcceptStatus::Accepted) {
        const double du = prev.observed_u - best.u;
        const double dv = prev.observed_v - best.v;
        if (du * du + dv * dv <= 1.0) {
          batch_conflict = true;
          break;
        }
      }
    }
    if (batch_conflict) {
      attempt.reject = RecoveryRejectReason::AssociationConflict;
      out.attempts.push_back(attempt);
      continue;
    }

    // Accept: reactivate + refresh observation.
    registry.reactivate_mapped_observation(
      c.track->id, best.u, best.v,
      frame.acquisition_stamp, frame.calibration_generation);
    attempt.observed_u = best.u;
    attempt.observed_v = best.v;
    attempt.status = RecoveryAcceptStatus::Accepted;
    attempt.reject = RecoveryRejectReason::None;
    ++out.diagnostics.accepted;
    out.attempts.push_back(attempt);
  }

  const auto t1 = std::chrono::steady_clock::now();
  out.diagnostics.recovery_time_s =
    std::chrono::duration<double>(t1 - t0).count();
  return out;
}

}  // namespace visual
}  // namespace nam
