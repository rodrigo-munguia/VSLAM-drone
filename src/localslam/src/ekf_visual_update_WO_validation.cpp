#include "ekf.hpp"
#include "ekf_Jacobians.hpp"
#include "ekf_visual_batch_block.hpp"
#include "../../common/Vision/vision.hpp"
#include "../../common/Transforms/Euler_to_Ra2b.hpp"

//----------------------------------------------------------------------------------------------------
// Function for updating system state and covariance matrix from visual (monocular) measurements
// No method for detecting measurements outliers is applied, i.e. it takes as truth the output from the matching process
// Rodrigo M. 2021
void EKF::Visual_update_WO_val()
{
  double v = sqrt(x(10) * x(10) + x(11) * x(11));  // current velocity over the x-y plane
  Visual_update_anchors_WO_val_e();                 // update with anchors

  if (v > PAR.Visual_update_min_vel_for_update_feats)
    Visual_update_feats_WO_val_e();  // update with feats
}

//----------------------------------------------------------------------------------------------------
void EKF::Visual_update_feats_WO_val_e()
{
  int n_obs = 0;
  for (int i = 0; i < static_cast<int>(FeatsDATA.size()); ++i) {
    if (FeatsDATA[i].matched) {
      ++n_obs;
    }
  }
  if (n_obs == 0) {
    return;
  }

  std::vector<localslam::VisualObsBlock> obs;
  obs.reserve(static_cast<size_t>(n_obs));
  const double r = pow(PAR.Sigma_cam_uv, 2);
  const bool use_q = quaternion_corrections_active();

  for (int i = 0; i < static_cast<int>(FeatsDATA.size()); ++i) {
    if (!FeatsDATA[i].matched) {
      continue;
    }
    const int idx_i = FeatsDATA[i].idx_i_state;
    const int idx_f = FeatsDATA[i].idx_f_state;
    arma::vec::fixed<3> pxyz = x.subvec(idx_i, idx_f);
    localslam::VisualObsBlock b;
    Jac_visual_uv_XYZ(
      pxyz, x, cam_parameters, Rr2c, t_c2r, b.Hr, b.Hm,
      PAR.Visual_update_attitude_update, use_q);
    b.has_landmark = true;
    b.landmark_idx_i = idx_i;
    b.inov(0) = FeatsDATA[i].MatchedPoint.x - FeatsDATA[i].PredictedPoint.x;
    b.inov(1) = FeatsDATA[i].MatchedPoint.y - FeatsDATA[i].PredictedPoint.y;
    b.r00 = r;
    b.r11 = r;
    obs.push_back(b);
  }

  localslam::structured_visual_batch_correct(x, P, obs);
  (void)apply_post_correction_quaternion_normalization();
}

//----------------------------------------------------------------------------------------------------
void EKF::Visual_update_anchors_WO_val_e()
{
  int n_obs = 0;
  for (int i = 0; i < static_cast<int>(AnchorsDATA.size()); ++i) {
    if (AnchorsDATA[i].matched) {
      ++n_obs;
    }
  }
  if (n_obs == 0) {
    return;
  }

  std::vector<localslam::VisualObsBlock> obs;
  obs.reserve(static_cast<size_t>(n_obs));
  const double r = pow(PAR.Sigma_cam_uv_anchors, 2);
  const bool use_q = quaternion_corrections_active();

  for (int i = 0; i < static_cast<int>(AnchorsDATA.size()); ++i) {
    if (!AnchorsDATA[i].matched) {
      continue;
    }
    arma::vec::fixed<3> pxyz = AnchorsDATA[i].AnchorState;
    localslam::VisualObsBlock b;
    Jac_visual_uv_XYZ(
      pxyz, x, cam_parameters, Rr2c, t_c2r, b.Hr, b.Hm,
      PAR.Visual_update_attitude_update, use_q);
    b.has_landmark = false;
    b.landmark_idx_i = -1;
    b.inov(0) = AnchorsDATA[i].MatchedPoint.x - AnchorsDATA[i].PredictedPoint.x;
    b.inov(1) = AnchorsDATA[i].MatchedPoint.y - AnchorsDATA[i].PredictedPoint.y;
    b.r00 = r;
    b.r11 = r;
    obs.push_back(b);
  }

  localslam::structured_visual_batch_correct(x, P, obs);
  (void)apply_post_correction_quaternion_normalization();
}
