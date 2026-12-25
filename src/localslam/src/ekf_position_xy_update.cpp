#include "ekf.hpp"
#include "external_xy_frame.hpp"
#include "historical_external_xy.hpp"

/*
% Initial States ***************************************************
% index  0    1   2    3   4   5   6    7  8  9  10  11  12
%       null phi theta psi w_x w_y w_z  x  y  z  v_x v_y v_z
% Position states
% x(7:9)= [x  y  z]  ->  Position in the navigation coordinate frame
*/

void EKF::seed_position_xy_variance(double variance)
{
  if (!(variance > 0.0) || !std::isfinite(variance)) {
    return;
  }
  if (P.n_rows > 8 && P.n_cols > 8) {
    P(7, 7) = variance;
    P(8, 8) = variance;
  }
}

bool EKF::Position_xy_update(const POS_XY & z_xy)
{
  if (!std::isfinite(z_xy.x) || !std::isfinite(z_xy.y)) {
    return false;
  }

  const int x_len = static_cast<int>(x.size());
  arma::mat H;
  H.resize(2, x_len);
  H(0, 7) = 1.0;
  H(1, 8) = 1.0;

  arma::vec::fixed<2> z;
  z(0) = z_xy.x;
  z(1) = z_xy.y;

  arma::vec::fixed<2> h;
  h(0) = x(7);
  h(1) = x(8);

  const double s = PAR.Sigma_position_update_xy;
  arma::mat::fixed<2, 2> R;
  R.zeros();
  R(0, 0) = s * s;
  R(1, 1) = s * s;

  arma::mat H_P = H * P;
  arma::mat S = H_P * H.t() + R;
  arma::mat K = P * H.t() * arma::inv(S);

  P = P - K * H_P;
  x = x + K * (z - h);
  (void)apply_post_correction_quaternion_normalization();
  return true;
}

void EKF::set_external_xy_aiding_active(bool active)
{
  external_xy_aiding_active_ = active;
}

void EKF::clear_external_xy_origin()
{
  external_xy_origin_ready_ = false;
  external_xy_origin_pending_ = true;
  external_xy_used_delayed_origin_ = false;
  external_xy_handover_completed_ = false;
  external_xy_t0_ns_ = -1;
  external_xy_t_cut_ns_ = -1;
  external_xy_last_fused_ns_ = -1;
  external_xy_fused_count_ = 0;
  external_xy_rejected_post_cut_ = 0;
  external_xy_handover_reason_.clear();
  external_xy_ref_n_x_ = 0.0;
  external_xy_ref_n_y_ = 0.0;
  external_xy_ref_l_x_ = 0.0;
  external_xy_ref_l_y_ = 0.0;
  external_xy_aiding_active_ = false;
}

bool EKF::set_external_xy_origin_at_t0(double ref_n_x, double ref_n_y)
{
  if (!std::isfinite(ref_n_x) || !std::isfinite(ref_n_y)) {
    return false;
  }
  external_xy_ref_n_x_ = ref_n_x;
  external_xy_ref_n_y_ = ref_n_y;
  // Normal C1 policy: internal origin at enable is (0,0).
  external_xy_ref_l_x_ = 0.0;
  external_xy_ref_l_y_ = 0.0;
  external_xy_origin_ready_ = true;
  external_xy_origin_pending_ = false;
  external_xy_used_delayed_origin_ = false;
  return true;
}

void EKF::begin_external_xy_aiding(int64_t t0_ns, int64_t t_cut_ns)
{
  external_xy_t0_ns_ = t0_ns;
  external_xy_t_cut_ns_ = t_cut_ns;
  external_xy_handover_completed_ = false;
  external_xy_handover_reason_.clear();
  external_xy_last_fused_ns_ = -1;
  external_xy_fused_count_ = 0;
  external_xy_rejected_post_cut_ = 0;
  external_xy_aiding_active_ = true;
}

bool EKF::latch_external_xy_cutoff(int64_t t_cut_ns, const std::string & reason)
{
  if (t_cut_ns < 0) {
    return false;
  }
  if (external_xy_handover_completed_) {
    return false;
  }
  if (external_xy_t_cut_ns_ >= 0 && t_cut_ns >= external_xy_t_cut_ns_) {
    // Never extend an earlier cut; still record reason if identical.
    return false;
  }
  external_xy_t_cut_ns_ = t_cut_ns;
  if (!reason.empty()) {
    external_xy_handover_reason_ = reason;
  }
  return true;
}

bool EKF::maybe_complete_external_xy_handover(int64_t time_ns, const char * reason)
{
  if (external_xy_handover_completed_) {
    return false;
  }
  if (!external_xy_aiding_active_) {
    return false;
  }
  if (external_xy_t_cut_ns_ < 0 || time_ns < 0) {
    return false;
  }
  if (time_ns < external_xy_t_cut_ns_) {
    return false;
  }
  external_xy_aiding_active_ = false;
  external_xy_handover_completed_ = true;
  if (reason != nullptr && *reason != '\0') {
    external_xy_handover_reason_ = reason;
  } else if (external_xy_handover_reason_.empty()) {
    external_xy_handover_reason_ = "cutoff";
  }
  return true;
}

bool EKF::External_xy_n_observe(double x_n, double y_n, int64_t meas_ns)
{
  if (!external_xy_aiding_active_) {
    return false;
  }
  if (!localslam::external_xy_finite(x_n, y_n)) {
    return false;
  }

  // Acquisition-time cutoff: at or after t_cut → no fuse; complete handover.
  if (meas_ns > 0 && external_xy_t_cut_ns_ >= 0 &&
      meas_ns >= external_xy_t_cut_ns_)
  {
    ++external_xy_rejected_post_cut_;
    (void)maybe_complete_external_xy_handover(meas_ns, "acquisition_cutoff");
    return false;
  }

  if (!external_xy_origin_ready_) {
    // Delayed t1 registration: synchronize refs to this measurement epoch.
    // Do not apply a zero-innovation update that shrinks covariance.
    const auto delayed = localslam::make_delayed_external_xy_origin(
      x_n, y_n, x(7), x(8), meas_ns > 0 ? meas_ns : 1);
    if (!delayed.ok) {
      return false;
    }
    external_xy_ref_n_x_ = delayed.ref_n_x;
    external_xy_ref_n_y_ = delayed.ref_n_y;
    external_xy_ref_l_x_ = delayed.ref_l_x;
    external_xy_ref_l_y_ = delayed.ref_l_y;
    external_xy_origin_ready_ = true;
    external_xy_origin_pending_ = false;
    external_xy_used_delayed_origin_ = true;
    return true;  // registered, not a fused position update
  }

  POS_XY z;
  localslam::external_xy_measurement_internal(
    x_n, y_n,
    external_xy_ref_n_x_, external_xy_ref_n_y_,
    external_xy_ref_l_x_, external_xy_ref_l_y_,
    z.x, z.y);
  if (!Position_xy_update(z)) {
    return false;
  }
  ++external_xy_fused_count_;
  if (meas_ns > 0) {
    external_xy_last_fused_ns_ = meas_ns;
  }
  return true;
}
