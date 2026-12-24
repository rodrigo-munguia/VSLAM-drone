#include "candidate_selector.hpp"

#include "quat_math.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace vmt
{
namespace
{

void set_msg(std::string * message, const char * text)
{
  if (message != nullptr) {
    *message = text;
  }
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

}  // namespace

CandidateSelector::CandidateSelector(const CandidateSelectionConfig & config)
: config_(config)
{
}

void CandidateSelector::set_config(const CandidateSelectionConfig & config)
{
  config_ = config;
}

bool CandidateSelector::orientation_separation_rad(
  const Quatd & a, const Quatd & b, double & rad_out)
{
  Quatd aa;
  Quatd bb;
  if (!quat_normalize(a, aa) || !quat_normalize(b, bb)) {
    return false;
  }
  bb = quat_align_sign(bb, aa);
  double d =
    aa[0] * bb[0] + aa[1] * bb[1] + aa[2] * bb[2] + aa[3] * bb[3];
  d = std::max(-1.0, std::min(1.0, d));
  rad_out = 2.0 * std::acos(d);
  return true;
}

bool CandidateSelector::log_determinant_spd(
  const cv::Matx66d & S, double & log_det_out)
{
  // Stable log(det) via eigenvalues of the symmetrized matrix (no raw det).
  cv::Mat evals;
  cv::eigen(cv::Mat(0.5 * (S + S.t())), evals);
  double sum = 0.0;
  for (int i = 0; i < 6; ++i) {
    const double ev = evals.at<double>(i);
    if (!(ev > 0.0) || !std::isfinite(ev)) {
      return false;
    }
    sum += std::log(ev);
  }
  log_det_out = sum;
  return true;
}

bool CandidateSelector::inflate_init_covariance(
  const Quatd & q,
  const cv::Matx<double, 7, 7> & R_in,
  double s_p,
  double s_theta,
  cv::Matx<double, 7, 7> & P0_out)
{
  if (!(s_p >= 0.0) || !(s_theta >= 0.0) || !std::isfinite(s_p) ||
    !std::isfinite(s_theta))
  {
    return false;
  }
  cv::Matx<double, 7, 6> G;
  if (!DirectPoseEkf::process_noise_jacobian(q, G)) {
    return false;
  }
  cv::Matx66d S = cv::Matx66d::zeros();
  for (int i = 0; i < 3; ++i) {
    S(i, i) = s_p;
    S(3 + i, 3 + i) = s_theta;
  }
  cv::Matx<double, 7, 7> Qinf = G * S * G.t();
  Qinf = 0.5 * (Qinf + Qinf.t());
  cv::Matx<double, 7, 7> P = R_in + Qinf;
  P = 0.5 * (P + P.t());
  Vec3d p_dummy(0, 0, 0);
  Vec3d p_out;
  Quatd q_out;
  return DirectPoseEkf::normalize_state_covariance(
    p_dummy, q, P, p_out, q_out, P0_out);
}

void CandidateSelector::classify_geometry(
  const PoseCandidateSet & set,
  std::vector<RankedCandidate> & ranked_out) const
{
  ranked_out.clear();
  ranked_out.reserve(set.candidates.size());
  for (std::size_t i = 0; i < set.candidates.size(); ++i) {
    const PoseCandidateItem & item = set.candidates[i];
    RankedCandidate rc;
    rc.set_index = static_cast<int>(i);
    rc.candidate_index = item.candidate_index;
    const MapMarkerMeasurement & m = item.measurement;

    if (m.marker_id != set.identity.marker_id) {
      rc.geometric_reject = CandidateGeometricReject::IdentityMismatch;
    } else if (m.stamp != set.stamp) {
      rc.geometric_reject = CandidateGeometricReject::TimestampMismatch;
    } else if (!m.pose_valid) {
      rc.geometric_reject = CandidateGeometricReject::InvalidPose;
    } else if (!m.covariance_valid) {
      rc.geometric_reject = CandidateGeometricReject::InvalidCovariance;
    } else if (!quat_finite(m.q_MA) ||
      !(std::isfinite(m.p_MA[0]) && std::isfinite(m.p_MA[1]) &&
        std::isfinite(m.p_MA[2])) ||
      !mat77_finite(m.covariance))
    {
      rc.geometric_reject = CandidateGeometricReject::NonFinite;
    } else {
      rc.geometric_reject = CandidateGeometricReject::None;
      rc.usable = true;
    }
    // Read-only diagnostic snapshot (does not affect ranking / gating).
    rc.has_pose = m.pose_valid;
    rc.p_MA = m.p_MA;
    rc.q_MA = m.q_MA;
    rc.reprojection_rmse = m.reprojection_rmse;
    rc.projected_size_px = m.projected_size_px;
    ranked_out.push_back(rc);
  }
}

AmbiguityDiagnostics CandidateSelector::characterize(
  const PoseCandidateSet & set,
  std::vector<RankedCandidate> & ranked_out) const
{
  classify_geometry(set, ranked_out);
  AmbiguityDiagnostics d;
  std::vector<int> usable_idx;
  for (std::size_t i = 0; i < ranked_out.size(); ++i) {
    if (ranked_out[i].usable) {
      usable_idx.push_back(static_cast<int>(i));
    }
  }
  d.usable_count = static_cast<int>(usable_idx.size());
  if (usable_idx.empty()) {
    return d;
  }

  d.rmse_min = std::numeric_limits<double>::infinity();
  d.rmse_max = -std::numeric_limits<double>::infinity();
  for (int ui : usable_idx) {
    const double rmse =
      set.candidates[static_cast<std::size_t>(ui)].measurement.reprojection_rmse;
    d.rmse_min = std::min(d.rmse_min, rmse);
    d.rmse_max = std::max(d.rmse_max, rmse);
  }
  d.rmse_spread = d.rmse_max - d.rmse_min;

  for (std::size_t a = 0; a < usable_idx.size(); ++a) {
    for (std::size_t b = a + 1; b < usable_idx.size(); ++b) {
      const auto & ma =
        set.candidates[static_cast<std::size_t>(usable_idx[a])].measurement;
      const auto & mb =
        set.candidates[static_cast<std::size_t>(usable_idx[b])].measurement;
      d.max_position_separation_m = std::max(
        d.max_position_separation_m, cv::norm(ma.p_MA - mb.p_MA));
      double ang = 0.0;
      if (orientation_separation_rad(ma.q_MA, mb.q_MA, ang)) {
        d.max_orientation_separation_rad =
          std::max(d.max_orientation_separation_rad, ang);
      }
    }
  }
  d.max_orientation_separation_deg =
    d.max_orientation_separation_rad * 180.0 / CV_PI;

  const bool pose_far =
    d.max_position_separation_m >= config_.ambiguous_position_m ||
    d.max_orientation_separation_deg >= config_.ambiguous_orientation_deg;
  const bool rmse_close = d.rmse_spread <= config_.ambiguous_rmse_spread_px;
  d.materially_ambiguous = (d.usable_count >= 2) && pose_far && rmse_close;
  return d;
}

bool CandidateSelector::evaluate_against_track(
  const DirectPoseEkf & ekf,
  const PoseCandidateSet & set,
  std::vector<RankedCandidate> & ranked_inout,
  std::string * message) const
{
  if (!ekf.initialized() || ekf.state().stamp != set.stamp) {
    set_msg(message, "EKF stamp must match candidate set stamp");
    return false;
  }
  for (RankedCandidate & rc : ranked_inout) {
    if (!rc.usable) {
      continue;
    }
    const MapMarkerMeasurement & m =
      set.candidates[static_cast<std::size_t>(rc.set_index)].measurement;
    MeasurementEvaluation ev;
    const EkfMeasureStatus st = ekf.evaluate(m, ev);
    rc.evaluated = true;
    rc.evaluation = ev;
    if (st != EkfMeasureStatus::Ok) {
      rc.admissible = false;
      continue;
    }
    double logdet = 0.0;
    rc.log_det_valid = log_determinant_spd(ev.S, logdet);
    rc.log_det_S = logdet;
    if (config_.enable_nis_gate) {
      rc.admissible = (ev.nis <= config_.nis_threshold);
    } else {
      rc.admissible = true;
    }
  }
  set_msg(message, "ok");
  return true;
}

int CandidateSelector::select_best(
  const std::vector<RankedCandidate> & ranked,
  CandidateRankingMode mode,
  bool require_admissible,
  std::string * message) const
{
  int best = -1;
  double best_score = std::numeric_limits<double>::infinity();
  int best_cand_id = std::numeric_limits<int>::max();

  for (std::size_t i = 0; i < ranked.size(); ++i) {
    const RankedCandidate & rc = ranked[i];
    if (!rc.usable) {
      continue;
    }
    if (require_admissible && !rc.admissible) {
      continue;
    }
    if (mode != CandidateRankingMode::ReprojectionRmse) {
      if (!rc.evaluated || rc.evaluation.status != EkfMeasureStatus::Ok) {
        continue;
      }
    }

    double score = 0.0;
    if (mode == CandidateRankingMode::ReprojectionRmse) {
      // Filled by caller via measurement — use evaluation placeholder:
      // score set externally... we need RMSE from set. Store in ranking_score
      // before calling, or pass set. Here expect ranking_score prefilled for RMSE
      // OR we use a convention: for RMSE mode, ranking_score must be set.
      score = rc.ranking_score;
    } else if (mode == CandidateRankingMode::MinimumNis) {
      score = rc.evaluation.nis;
    } else {
      if (!rc.log_det_valid) {
        continue;
      }
      score = rc.evaluation.nis + rc.log_det_S;
      if (!std::isfinite(score)) {
        continue;
      }
    }

    const bool better = (score < best_score) ||
      (score == best_score && rc.candidate_index < best_cand_id) ||
      (score == best_score && rc.candidate_index == best_cand_id &&
        (best < 0 || rc.set_index < best));
    if (better) {
      best_score = score;
      best = rc.set_index;
      best_cand_id = rc.candidate_index;
    }
  }

  if (best < 0) {
    set_msg(message, "no selectable candidate");
  } else {
    set_msg(message, "ok");
  }
  return best;
}

}  // namespace vmt
