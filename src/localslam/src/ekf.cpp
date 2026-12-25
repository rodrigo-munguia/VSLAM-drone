#include "external_xy_frame.hpp"
#include "ekf.hpp"
#include "attitude_representation.hpp"
#include "ekf_Jacobians.hpp"
#include "ekf_quat_ingress.hpp"
#include "ekf_quat_prediction.hpp"
#include "ekf_quat_system_init.hpp"
#include "ekf_quat_visual.hpp"
#include "ls_pos_apply_policy.hpp"
#include "dynamic_diag.hpp"
#include "stage_profile.hpp"
#include "time_diag.hpp"
#include "lc_test_a1_drift_inject.hpp"
#include "meas_time_config.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <stdexcept>
#include <string>
#include "../../common/Transforms/Euler_to_Ra2b.hpp"
#include "../../common/Transforms/Ra2b_TO_Quat_a2b.hpp"
#include "../../common/Transforms/AngleWrap.hpp"
#include "../../common/Transforms/quaternion_math.hpp"
#include "../../common/Vision/vision.hpp"


typedef std::vector<double> vec_t;

namespace
{
void activate_configured_attitude_session(
  parameters & par, localslam::AttitudeRepresentationSession & session)
{
  // Refuses incomplete quaternion (readiness gate) and unknown values.
  localslam::validate_attitude_representation_configuration(par);
  session.lock(localslam::attitude_representation_of(par));
}

// LSLAM-PERF-I3a: measurement-time prediction write set is robot state +
// Prr/Prm/Pmr (+ Pc). Landmark means and Pmm are unchanged by noise-driven
// prediction (Euler and quaternion). Snapshot once per propagation interval.
struct PredictionRollbackBackup {
  arma::vec::fixed<13> x_robot;
  arma::mat::fixed<13, 13> Prr;
  arma::mat Prm;
  arma::mat Pmr;
  arma::mat::fixed<2, 2> Pc;
  arma::uword n{0};
};

PredictionRollbackBackup capture_prediction_rollback(
  const arma::vec & x, const arma::mat & P, const arma::mat::fixed<2, 2> & Pc)
{
  PredictionRollbackBackup b;
  b.n = x.n_elem;
  b.x_robot = x.subvec(0, 12);
  b.Prr = P(arma::span(0, 12), arma::span(0, 12));
  b.Pc = Pc;
  if (b.n > 13) {
    b.Prm = P(arma::span(0, 12), arma::span(13, b.n - 1));
    b.Pmr = P(arma::span(13, b.n - 1), arma::span(0, 12));
  }
  return b;
}

void restore_prediction_rollback(
  arma::vec & x,
  arma::mat & P,
  arma::mat::fixed<2, 2> & Pc,
  const PredictionRollbackBackup & b)
{
  x.subvec(0, 12) = b.x_robot;
  P(arma::span(0, 12), arma::span(0, 12)) = b.Prr;
  if (b.n > 13) {
    P(arma::span(0, 12), arma::span(13, b.n - 1)) = b.Prm;
    P(arma::span(13, b.n - 1), arma::span(0, 12)) = b.Pmr;
  }
  Pc = b.Pc;
}
}  // namespace


void EKF::system_init(DATA &dat)
{
       use_c1_attitude_measurements_ = false;

       activate_configured_attitude_session(PAR, attitude_session_);

       if (attitude_session_.representation() ==
           localslam::AttitudeRepresentation::Quaternion)
       {
         if (PAR.Attitude_update == true && dat.data_type != "attitude") {
           return;
         }
         if (!system_init_quat_mode0(dat)) {
           return;
         }
         return;
       }

       if(PAR.Attitude_update == true)
       {
          if (dat.data_type == "attitude")
          {
              // LEGACY QUARANTINE: init_quat_system_state(dat);  // do not revive
              init_euler_system_statet(dat);
              initialized = true;
          }       
       }
       else
       {
             init_euler_system_statet(dat);
             initialized = true;
       }

  if (initialized && uses_timestamp_driven_prediction()) {
    latch_authoritative_state_time_after_init(dat);
  }

}

void EKF::system_init_c1_orientation(
  DATA & dat, double phi0, double theta0, double psi0, double east_mps, double north_mps)
{
  if (dat.data_type != "attitude" && PAR.Attitude_update) {
    return;
  }
  activate_configured_attitude_session(PAR, attitude_session_);
  if (attitude_session_.representation() ==
      localslam::AttitudeRepresentation::Quaternion)
  {
    arma::vec::fixed<4> q;
    if (!localslam::euler_rpy_to_nav_to_body_quaternion(phi0, theta0, psi0, q)) {
      return;
    }
    (void)system_init_quat_c1(dat, q, east_mps, north_mps);
    return;
  }
  init_euler_system_statet(dat);
  // Architecture C1: actual orientation in EKF; nav axes independent of body heading.
  x(1) = phi0;
  x(2) = theta0;
  x(3) = psi0;
  // The historical observations describe the horizontal navigation velocity.
  // The Euler prediction propagates position using R_body_to_nav times velocity.
  double rotation[9];
  Euler_to_Ra2b_colum_major(phi0, theta0, psi0, rotation);
  arma::vec::fixed<3> navigation_velocity;
  localslam::external_n_to_internal_l(
    east_mps, north_mps, navigation_velocity(0), navigation_velocity(1));
  navigation_velocity(2) = 0.0;
  const arma::mat::fixed<3, 3> nav_to_body(rotation);
  x.subvec(10, 12) = nav_to_body * navigation_velocity;
  yaw_at_home = 0.0;
  use_c1_attitude_measurements_ = true;
  initialized = true;
  if (uses_timestamp_driven_prediction()) {
    latch_authoritative_state_time_after_init(dat);
  }
}

bool EKF::system_init_quat_mode0(DATA & dat)
{
  // Snapshot for atomic failure (no partial init).
  const bool was_init = initialized;
  const arma::vec x_backup = x;
  const arma::mat P_backup = P;
  const double yaw_backup = yaw_at_home;
  const bool c1_backup = use_c1_attitude_measurements_;

  auto restore = [&]() {
    initialized = was_init;
    x = x_backup;
    P = P_backup;
    yaw_at_home = yaw_backup;
    use_c1_attitude_measurements_ = c1_backup;
  };

  use_c1_attitude_measurements_ = false;
  // Lock Quaternion session without opening the operational readiness gate
  // (same pattern as test_enable_quaternion_correction_hooks).
  try {
    attitude_session_.lock(localslam::AttitudeRepresentation::Quaternion);
  } catch (...) {
    restore();
    return false;
  }

  arma::vec::fixed<4> q0;
  if (!localslam::euler_rpy_to_nav_to_body_quaternion(
        PAR.Robot_init_roll, PAR.Robot_init_pitch, PAR.Robot_init_yaw, q0)) {
    restore();
    return false;
  }

  arma::mat::fixed<13, 13> P0;
  if (!localslam::construct_initial_robot_covariance_quat(q0, P0)) {
    restore();
    return false;
  }

  x.resize(PAR.Robot_state_size);
  P.resize(PAR.Robot_state_size, PAR.Robot_state_size);
  x.zeros();
  P.zeros();
  Pc.zeros();
  Cl_radius_uncertainty = 0;
  Compute_Pc_flag = (PAR.CL_Compute_Cp_from_start == true);

  yaw_at_home = dat.att.yaw;
  AngleWrap(yaw_at_home);
  initialization_epoch_t0_ns_ = -1;
  reset_altitude_home();
  clear_external_xy_origin();
  set_external_xy_aiding_active(false);

  x.subvec(0, 3) = q0;
  x(4) = 0;
  x(5) = 0;
  x(6) = 0;
  x(7) = PAR.Robot_init_x;
  x(8) = PAR.Robot_init_y;
  x(9) = PAR.Robot_init_z;
  x(10) = 0;
  x(11) = 0;
  x(12) = 0;
  P = P0;

  // Cam / map reset (same as init_euler_system_statet).
  cam_parameters.distortions = &PAR.Mono_cam_distortions[0];
  cam_parameters.cc[0] = PAR.Mono_cam_cc_u;
  cam_parameters.cc[1] = PAR.Mono_cam_cc_v;
  cam_parameters.fc[0] = PAR.Mono_cam_fc_u;
  cam_parameters.fc[1] = PAR.Mono_cam_fc_v;
  cam_parameters.alpha_c = PAR.Mono_cam_alpha_c;
  t_c2r(0) = PAR.Mono_cam_2_robot_pos_x;
  t_c2r(1) = PAR.Mono_cam_2_robot_pos_y;
  t_c2r(2) = PAR.Mono_cam_2_robot_pos_z;
  double Ra2b_c[9];
  Euler_to_Ra2b_colum_major(
    PAR.Mono_cam_2_robot_axis_x, PAR.Mono_cam_2_robot_axis_y,
    PAR.Mono_cam_2_robot_axis_z, Ra2b_c);
  {
    arma::mat Rr2c_t(Ra2b_c, 3, 3);
    Rr2c = Rr2c_t;
  }
  FeatsDATA.clear();
  AnchorsDATA.clear();
  NewKF_available = false;
  NewRobotState_available = false;
  New_KF_cl = false;
  visual_update_executed_ = false;

  initialized = true;
  if (uses_timestamp_driven_prediction()) {
    latch_authoritative_state_time_after_init(dat);
  }
  return true;
}

bool EKF::system_init_quat_c1(
  DATA & dat, const arma::vec::fixed<4> & q_n2b,
  double east_mps, double north_mps)
{
  if (dat.data_type != "attitude" && PAR.Attitude_update) {
    return false;
  }

  const bool was_init = initialized;
  const arma::vec x_backup = x;
  const arma::mat P_backup = P;
  const double yaw_backup = yaw_at_home;
  const bool c1_backup = use_c1_attitude_measurements_;

  auto restore = [&]() {
    initialized = was_init;
    x = x_backup;
    P = P_backup;
    yaw_at_home = yaw_backup;
    use_c1_attitude_measurements_ = c1_backup;
  };

  try {
    attitude_session_.lock(localslam::AttitudeRepresentation::Quaternion);
  } catch (...) {
    restore();
    return false;
  }

  arma::vec::fixed<4> q0;
  if (!common::quat_normalize(q_n2b, q0)) {
    restore();
    return false;
  }

  arma::mat::fixed<13, 13> P0;
  if (!localslam::construct_initial_robot_covariance_quat(q0, P0)) {
    restore();
    return false;
  }

  arma::vec::fixed<3> navigation_velocity;
  localslam::external_n_to_internal_l(
    east_mps, north_mps, navigation_velocity(0), navigation_velocity(1));
  navigation_velocity(2) = 0.0;
  arma::vec::fixed<3> v_body;
  if (!localslam::nav_velocity_to_body(
        q0, navigation_velocity(0), navigation_velocity(1), navigation_velocity(2),
        v_body)) {
    restore();
    return false;
  }

  x.resize(PAR.Robot_state_size);
  P.resize(PAR.Robot_state_size, PAR.Robot_state_size);
  x.zeros();
  P.zeros();
  Pc.zeros();
  Cl_radius_uncertainty = 0;
  Compute_Pc_flag = (PAR.CL_Compute_Cp_from_start == true);

  initialization_epoch_t0_ns_ = -1;
  reset_altitude_home();
  clear_external_xy_origin();
  set_external_xy_aiding_active(false);

  x.subvec(0, 3) = q0;
  x(4) = 0;
  x(5) = 0;
  x(6) = 0;
  x(7) = PAR.Robot_init_x;
  x(8) = PAR.Robot_init_y;
  x(9) = PAR.Robot_init_z;
  x.subvec(10, 12) = v_body;
  P = P0;

  yaw_at_home = 0.0;
  use_c1_attitude_measurements_ = true;

  cam_parameters.distortions = &PAR.Mono_cam_distortions[0];
  cam_parameters.cc[0] = PAR.Mono_cam_cc_u;
  cam_parameters.cc[1] = PAR.Mono_cam_cc_v;
  cam_parameters.fc[0] = PAR.Mono_cam_fc_u;
  cam_parameters.fc[1] = PAR.Mono_cam_fc_v;
  cam_parameters.alpha_c = PAR.Mono_cam_alpha_c;
  t_c2r(0) = PAR.Mono_cam_2_robot_pos_x;
  t_c2r(1) = PAR.Mono_cam_2_robot_pos_y;
  t_c2r(2) = PAR.Mono_cam_2_robot_pos_z;
  double Ra2b_c[9];
  Euler_to_Ra2b_colum_major(
    PAR.Mono_cam_2_robot_axis_x, PAR.Mono_cam_2_robot_axis_y,
    PAR.Mono_cam_2_robot_axis_z, Ra2b_c);
  {
    arma::mat Rr2c_t(Ra2b_c, 3, 3);
    Rr2c = Rr2c_t;
  }
  FeatsDATA.clear();
  AnchorsDATA.clear();
  NewKF_available = false;
  NewRobotState_available = false;
  New_KF_cl = false;
  visual_update_executed_ = false;

  initialized = true;
  if (uses_timestamp_driven_prediction()) {
    latch_authoritative_state_time_after_init(dat);
  }
  return true;
}
//----------------------------------------------
void EKF::init_euler_system_statet(DATA &dat)
{
  
  x.resize(PAR.Robot_state_size);
  P.resize(PAR.Robot_state_size,PAR.Robot_state_size);
  x.zeros();
  P.zeros();
  Pc.zeros();
  Cl_radius_uncertainty = 0;
  if(PAR.CL_Compute_Cp_from_start == true)
    Compute_Pc_flag = true;
  else
    Compute_Pc_flag = false;

  yaw_at_home = dat.att.yaw;
  AngleWrap(yaw_at_home);
  initialization_epoch_t0_ns_ = -1;
  reset_altitude_home();
  clear_external_xy_origin();
  set_external_xy_aiding_active(false);

  double axis_x = PAR.Robot_init_roll ;
  double axis_y = PAR.Robot_init_pitch ;
  double axis_z = PAR.Robot_init_yaw;
  //double axis_z = yaw_at_home;
  double x_init = PAR.Robot_init_x;
  double y_init = PAR.Robot_init_y;
  double z_init = PAR.Robot_init_z;

  x(0) = 0; 
  x(1) = axis_x;
  x(2) = axis_y;
  x(3) = axis_z;
  x(4) = 0;
  x(5) = 0;
  x(6) = 0;
  x(7) = x_init;
  x(8) = y_init;
  x(9) = z_init;
  x(10) = 0;
  x(11) = 0;
  x(12) = 0;

  //cout << "x_0 norm " << arma::norm(x) << endl;
  cout << "-> robot state vector initialized " << endl;

  //P = eye(PAR.Robot_state_size,PAR.Robot_state_size)*numeric_limits<double>::epsilon();
  double eps = numeric_limits<double>::epsilon()  ;
  arma::vec::fixed<13> p_ini = {0, .01, .01, .01, .01, .01, .01, eps, eps, eps, .0001, .0001, .0001};
  // E5e-A3a: assign intended initial variances (matches quat init path).
  // p_ini entries are variances (rad^2 / (m/s)^2 / …), length 13 ≡ Robot_state_size.
  P = arma::diagmat(p_ini);

  //-------------------------------------------------------------------------------  
  cam_parameters.distortions = &PAR.Mono_cam_distortions[0];
  cam_parameters.cc[0] = PAR.Mono_cam_cc_u;
  cam_parameters.cc[1] = PAR.Mono_cam_cc_v;
  cam_parameters.fc[0] = PAR.Mono_cam_fc_u;
  cam_parameters.fc[1] = PAR.Mono_cam_fc_v;
  cam_parameters.alpha_c = PAR.Mono_cam_alpha_c;
         
  t_c2r(0) = PAR.Mono_cam_2_robot_pos_x;
  t_c2r(1) = PAR.Mono_cam_2_robot_pos_y;
  t_c2r(2) = PAR.Mono_cam_2_robot_pos_z;        

  double cam_axis_x = PAR.Mono_cam_2_robot_axis_x;
  double cam_axis_y = PAR.Mono_cam_2_robot_axis_y;
  double cam_axis_z = PAR.Mono_cam_2_robot_axis_z;
  double Ra2b_c[9];
  Euler_to_Ra2b_colum_major(cam_axis_x, cam_axis_y, cam_axis_z, Ra2b_c);
  arma::mat Rr2c_t(Ra2b_c,3,3); // camera to robot rotation matrix 
  Rr2c = Rr2c_t;
  //-------------------------------------------------------------------------------- 

  FeatsDATA.clear();
  AnchorsDATA.clear();
  NewKF_available = false;
  NewRobotState_available = false;
  New_KF_cl = false;
  visual_update_executed_ = false;

 
 
}
//----------------------------------------------------------
void EKF::init_quat_system_state(DATA &dat)
{ 
  x.resize(PAR.Robot_state_size);
  P.resize(PAR.Robot_state_size,PAR.Robot_state_size);
  x.zeros();
  P.zeros();

  Pc.zeros();
  Cl_radius_uncertainty = 0;
  if(PAR.CL_Compute_Cp_from_start == true)
    Compute_Pc_flag = true;
  else
    Compute_Pc_flag = false;

  yaw_at_home = dat.att.yaw;
  AngleWrap(yaw_at_home);
  reset_altitude_home();
  clear_external_xy_origin();
  set_external_xy_aiding_active(false);

  double axis_x = PAR.Robot_init_roll ;
  double axis_y = PAR.Robot_init_pitch ;
  double axis_z = PAR.Robot_init_yaw;
  //double axis_z = yaw_at_home;
  double x_init = PAR.Robot_init_x;
  double y_init = PAR.Robot_init_y;
  double z_init = PAR.Robot_init_z;
  double Ra2b[9];

  Euler_to_Ra2b_colum_major(axis_x, axis_y, axis_z, Ra2b);    

  double q_int[4];
  Ra2b_TO_Quat_a2b(Ra2b,q_int);

  x(0) = q_int[0];
  x(1) = q_int[1];
  x(2) = q_int[2];
  x(3) = q_int[3];
  x(4) = numeric_limits<double>::epsilon();
  x(5) = numeric_limits<double>::epsilon();
  x(6) = numeric_limits<double>::epsilon();
  x(7) = x_init;
  x(8) = y_init;
  x(9) = z_init;
  x(10) = numeric_limits<double>::epsilon();
  x(11) = numeric_limits<double>::epsilon();
  x(12) = numeric_limits<double>::epsilon();

  //P = eye(PAR.Robot_state_size,PAR.Robot_state_size)*numeric_limits<double>::epsilon();
  double eps = numeric_limits<double>::epsilon()  ;
  arma::vec::fixed<13> p_ini = {eps, eps, eps, eps, eps, eps, eps, eps, eps, eps, eps, eps, eps};
  
  //P = eye(PAR.Robot_state_size,PAR.Robot_state_size)*p_ini;
  P = arma::diagmat(p_ini);
  
  //-------------------------------------------------------------------------------  
  cam_parameters.distortions = &PAR.Mono_cam_distortions[0];
  cam_parameters.cc[0] = PAR.Mono_cam_cc_u;
  cam_parameters.cc[1] = PAR.Mono_cam_cc_v;
  cam_parameters.fc[0] = PAR.Mono_cam_fc_u;
  cam_parameters.fc[1] = PAR.Mono_cam_fc_v;
  cam_parameters.alpha_c = PAR.Mono_cam_alpha_c;
         
  t_c2r(0) = PAR.Mono_cam_2_robot_pos_x;
  t_c2r(1) = PAR.Mono_cam_2_robot_pos_y;
  t_c2r(2) = PAR.Mono_cam_2_robot_pos_z;        

  double cam_axis_x = PAR.Mono_cam_2_robot_axis_x;
  double cam_axis_y = PAR.Mono_cam_2_robot_axis_y;
  double cam_axis_z = PAR.Mono_cam_2_robot_axis_z;
  double Ra2b_c[9];
  Euler_to_Ra2b_colum_major(cam_axis_x, cam_axis_y, cam_axis_z, Ra2b_c);
  arma::mat Rr2c_t(Ra2b_c,3,3); // camera to robot rotation matrix 
  Rr2c = Rr2c_t;


  //-------------------------------------------------------------------------------- 
  FeatsDATA.clear();
  AnchorsDATA.clear();
  NewKF_available = false;
  NewRobotState_available = false;
  New_KF_cl = false;
  visual_update_executed_ = false;

  cout << "lslam state initialized" << endl;
  cout << x << endl;

  

}
//----------------------------------------------
/**
 * Apply one measurement (or an empty DATA on the unmigrated odometry idle path).
 *
 * noise_driven: timestamp-driven only. Predict to the measurement acquisition
 * time; equal-time updates skip prediction; late or excessive-gap samples are
 * rejected. Regular-cycle callers often pre-align t_state.
 *
 * Odometry models (not migrated): wall-paced idle plus odometry-driven
 * process models.
 */
void EKF::ekf_step(DATA &dat)
{   
    const auto step_t0 = std::chrono::steady_clock::now();

    // Record consumed acquisition time (diagnostic). Authoritative t_state
    // is committed after a successful timestamp-driven update below.
    if (!dat.data_type.empty() && dat.data_type != "null") {
      note_consumed_measurement_time(dat);
    }

    const bool meas_time_path = measurement_time_path_active();
    const std::string consumed_data_type = dat.data_type;
    MeasStepContext mctx{};
    if (meas_time_path) {
      mctx = run_measurement_time_prediction(dat);
      if (mctx.rejected) {
        if (localslam::time_diag::enabled() && mctx.reject_reason != nullptr) {
          localslam::time_diag::record_measurement_rejected(
            consumed_data_type.c_str(), mctx.reject_reason);
        }
        dat.data_type = "";
      }
    }

    static auto ct_i = std::chrono::high_resolution_clock::now(); // for computation time 
    
    static auto dt_i = std::chrono::high_resolution_clock::now(); // for compute delta_t and 
    static auto last_time = std::chrono::high_resolution_clock::now();
    static auto last_time_data = std::chrono::high_resolution_clock::now();

    static double total_comp_time = 0;
    static double total_exec_time = 0;

    static int n_o = 0;

        //----- ekf prediction --------------------------------------------------------------------
            bool prediction_done = false;
            if (!meas_time_path &&
                localslam::prediction_model_needs_timing_update(PAR)) {
            dt_i = std::chrono::high_resolution_clock::now();            
            auto elapsed = std::chrono::duration_cast<std::chrono::nanoseconds>(dt_i - last_time);            
            const double elapsed_wall_s = elapsed.count() * 1e-9;
            double  delta_t = elapsed_wall_s;
            if(delta_t > PAR.Mono_cam_frame_period)delta_t = PAR.Mono_cam_frame_period;
            
            if(PAR.Data_origin == "dataset")                
                {
                 
                  delta_t = delta_t*PAR.x_vel_run_time;
                }
            
                
            if( delta_t > 1/(double)PAR.Max_freq_output || dat.data_type != "")
            {   
                
                

                bool receiving_data;
                if(dat.data_type != "")
                {
                  last_time_data = std::chrono::high_resolution_clock::now();  
                }
                
                auto ct_d = std::chrono::high_resolution_clock::now();
                auto elapsed_last_data = std::chrono::duration_cast<std::chrono::nanoseconds>(ct_d - last_time_data);
                double et_since_last_data = elapsed_last_data .count() * 1e-9; 
                if(et_since_last_data > .1)
                { 
                    // if no data has been received by a period o time, set flag
                    receiving_data = false;
                }
                else
                {
                    receiving_data = true;
                }
                
             // ct_i = std::chrono::high_resolution_clock::now();  
             // cout << delta_t << endl;
     
              if(receiving_data == true && Compute_Pc_flag == true)
                {
                  {
                    localslam::stage_profile::Scoped _sp(
                      "prediction", static_cast<int>(x.size()));
                    prediction_compute_CL_cov(delta_t);
                  }
                } 
              
              prediction_done = true;
              if (localslam::time_diag::enabled()) {
                localslam::time_diag::PredictionObs obs;
                obs.elapsed_wall_s = elapsed_wall_s;
                obs.mono_cam_frame_period_s = PAR.Mono_cam_frame_period;
                obs.max_freq_output = PAR.Max_freq_output;
                obs.data_origin = PAR.Data_origin;
                obs.x_vel_run_time = PAR.x_vel_run_time;
                obs.data_type = dat.data_type;
                obs.receiving_data = receiving_data;
                obs.prediction_model = PAR.Prediction_model;
                const auto rec = localslam::time_diag::observe_prediction_step(obs);
                localslam::time_diag::record_prediction_step(obs, rec);
              }
              last_time = dt_i;
            } else if (localslam::time_diag::enabled()) {
              localslam::time_diag::PredictionObs obs;
              obs.elapsed_wall_s = elapsed_wall_s;
              obs.mono_cam_frame_period_s = PAR.Mono_cam_frame_period;
              obs.max_freq_output = PAR.Max_freq_output;
              obs.data_origin = PAR.Data_origin;
              obs.x_vel_run_time = PAR.x_vel_run_time;
              obs.data_type = dat.data_type;
              obs.receiving_data = true;
              obs.prediction_model = PAR.Prediction_model;
              const auto rec = localslam::time_diag::observe_prediction_step(obs);
              localslam::time_diag::record_prediction_step(obs, rec);
            }
            }  // unmigrated odometry-model wall-clock idle
            
            //-------------- end EKF prediction ------------------------------------------------------

            if(dat.data_type == "odometry_vw" && PAR.Prediction_model == "odometry_vw_robot")
            {
                // NEEDS TIMING UPDATE: not migrated to timestamp-driven cycle.
                prediction_euler_odometry_vw_robot(dat.odov);
            }

            if(dat.data_type == "odometry_diff" && PAR.Prediction_model == "differential_robot")
            {
                // NEEDS TIMING UPDATE: not migrated to timestamp-driven cycle.
                prediction_euler_differential_robot(dat.odod);
            }


            if(dat.data_type == "frame")
            {
              
               ct_i = std::chrono::high_resolution_clock::now();  

               localslam::dynamic_diag::Row vis_b;
               if (localslam::dynamic_diag::enabled()) {
                 vis_b.mono_ms = localslam::dynamic_diag::mono_ms_now();
                 vis_b.stage = "VIS";
                 vis_b.phase = "before";
                 vis_b.meas_time_ms = dat.frame.time != 0 ? dat.frame.time : dat.time;
                 localslam::dynamic_diag::snapshot_state(vis_b, x, P, quaternion_corrections_active());
                 localslam::dynamic_diag::push(vis_b);
               }
               if(PAR.Visual_update)Visual_update_e(&dat.frame);
               if (localslam::dynamic_diag::enabled()) {
                 localslam::dynamic_diag::Row vis_a = vis_b;
                 vis_a.mono_ms = localslam::dynamic_diag::mono_ms_now();
                 vis_a.phase = "after";
                 localslam::dynamic_diag::snapshot_state(vis_a, x, P, quaternion_corrections_active());
                 localslam::dynamic_diag::fill_deltas(vis_a, vis_b);
                 localslam::dynamic_diag::push(vis_a);
               }

               auto ct_f = std::chrono::high_resolution_clock::now();
               auto elapsed = std::chrono::duration_cast<std::chrono::nanoseconds>(ct_f - ct_i);
               double comp_time_per_frame = elapsed.count() * 1e-9;
               
               total_comp_time = total_comp_time + comp_time_per_frame;
              // cout << "computation time per frame(s): " << comp_time_per_frame << endl;
              // cout << "total exec time(s): " << total_exec_time << " total comp time(s): " << total_comp_time << endl;
              // cout << n_o << endl;
               if(PAR.Stats){
                store.time_per_frame.first.push_back(total_exec_time);
                store.time_per_frame.second.push_back(comp_time_per_frame);                
                store.total_exec_time = total_exec_time;
                store.total_comp_time = total_comp_time;
                Store_info(total_exec_time);
              }
              if (localslam::time_diag::enabled()) {
                localslam::time_diag::record_stage_ms(
                  "visual", comp_time_per_frame * 1000.0);
              }

            }

            if(dat.data_type == "alt")
            {
              //cout << "Altitude:" << dat.alt.altitude << endl;
              localslam::dynamic_diag::Row alt_b;
              if (localslam::dynamic_diag::enabled() && PAR.Altitude_update) {
                alt_b.mono_ms = localslam::dynamic_diag::mono_ms_now();
                alt_b.stage = "ALT";
                alt_b.phase = "before";
                alt_b.meas_time_ms = dat.alt.time != 0 ? dat.alt.time : dat.time;
                localslam::dynamic_diag::snapshot_state(alt_b, x, P, quaternion_corrections_active());
                localslam::dynamic_diag::push(alt_b);
              }
              if (PAR.Altitude_update) {
                localslam::stage_profile::Scoped _sp(
                  "altitude", static_cast<int>(x.size()));
                Altitude_update(dat.alt);
              }
              if (localslam::dynamic_diag::enabled() && PAR.Altitude_update) {
                localslam::dynamic_diag::Row alt_a = alt_b;
                alt_a.mono_ms = localslam::dynamic_diag::mono_ms_now();
                alt_a.phase = "after";
                localslam::dynamic_diag::snapshot_state(alt_a, x, P, quaternion_corrections_active());
                localslam::dynamic_diag::fill_deltas(alt_a, alt_b);
                localslam::dynamic_diag::push(alt_a);
              }

            }
            if (dat.data_type == "pos_xy") {
              // A3/A4: POS_XY.x/y are normalized external N; cutoff by acquisition time.
              int64_t meas_ns = 0;
              const TimestampNs t_acq = data_acquisition_time(dat);
              if (t_acq.valid) {
                meas_ns = t_acq.ns;
              }
              {
                localslam::stage_profile::Scoped _sp(
                  "external_xy", static_cast<int>(x.size()));
                (void)External_xy_n_observe(dat.pos_xy.x, dat.pos_xy.y, meas_ns);
              }
            }
            if(dat.data_type == "speed")
            {
              //cout << "Speed : " << dat.spd.speedX << " " << dat.spd.speedY << " " << dat.spd.speedX << endl;
              //cout << "position before update : " << x(7) << " " << x(8) << " " << x(9) << endl;
              if (PAR.Speed_update) {
                localslam::stage_profile::Scoped _sp(
                  "speed", static_cast<int>(x.size()));
                Speed_Update_nav_euler(dat.spd);
              }
              //cout << "position after update : " << x(7) << " " << x(8) << " " << x(9) << endl; 

            }
            if(dat.data_type == "attitude")
            {       
              
              //cout << "roll: " << dat.att.roll*(180/3.1416) <<  " pitch: " << dat.att.pitch*(180/3.1416)  << " yaw: " << dat.att.yaw*(180/3.1416) <<endl;
              //cout << "sum_dt " << sum_dt << endl; 
              //cout << "b: " << x(0) << " " << x(1)*(180/3.1416) << " " << x(2)*(180/3.1416) << " "<<  x(3)*(180/3.1416) << endl;
              localslam::dynamic_diag::Row att_b;
              if (localslam::dynamic_diag::enabled() && PAR.Attitude_update) {
                att_b.mono_ms = localslam::dynamic_diag::mono_ms_now();
                att_b.stage = "AHRS";
                att_b.phase = "before";
                att_b.meas_time_ms = dat.att.time != 0 ? dat.att.time : dat.time;
                localslam::dynamic_diag::snapshot_state(att_b, x, P, quaternion_corrections_active());
                localslam::dynamic_diag::push(att_b);
              }
              if (PAR.Attitude_update) {
                localslam::stage_profile::Scoped _sp(
                  "attitude", static_cast<int>(x.size()));
                if (quaternion_corrections_active()) {
                  if (dat.att.has_quat) {
                    arma::vec::fixed<4> q_meas(
                      {dat.att.qw, dat.att.qx, dat.att.qy, dat.att.qz});
                    bool q_ok = true;
                    if (!use_c1_attitude_measurements_) {
                      arma::vec::fixed<4> q_al;
                      q_ok = localslam::apply_yaw_home_reference_nav_to_body(
                        q_meas, yaw_at_home, q_al);
                      if (q_ok) {
                        q_meas = q_al;
                      }
                    }
                    if (q_ok) {
                      (void)Attitude_quat_nav_to_body_Update_from_quat(q_meas);
                    }
                  } else {
                    (void)Attitude_quat_nav_to_body_Update(dat.att);
                  }
                } else {
                  Attitude_euler_Update(dat.att);
                }
              }
              if (localslam::dynamic_diag::enabled() && PAR.Attitude_update) {
                localslam::dynamic_diag::Row att_a = att_b;
                att_a.mono_ms = localslam::dynamic_diag::mono_ms_now();
                att_a.phase = "after";
                localslam::dynamic_diag::snapshot_state(att_a, x, P, quaternion_corrections_active());
                localslam::dynamic_diag::fill_deltas(att_a, att_b);
                localslam::dynamic_diag::push(att_a);
              }
              //cout << "a: " << x(0) << " " << x(1)*(180/3.1416) << " " << x(2)*(180/3.1416) << " "<<  x(3)*(180/3.1416) << endl;              

            }
            
            if(dat.data_type == "rangetobase")
            {
              localslam::dynamic_diag::Row rng_b;
              if (localslam::dynamic_diag::enabled() && PAR.Rangetobase_update) {
                rng_b.mono_ms = localslam::dynamic_diag::mono_ms_now();
                rng_b.stage = "RANGE";
                rng_b.phase = "before";
                rng_b.meas_time_ms = dat.rangetobase.time != 0 ? dat.rangetobase.time : dat.time;
                localslam::dynamic_diag::snapshot_state(rng_b, x, P, quaternion_corrections_active());
                localslam::dynamic_diag::push(rng_b);
              }
              if (PAR.Rangetobase_update) {
                localslam::stage_profile::Scoped _sp(
                  "range", static_cast<int>(x.size()));
                Rangetobase_update(dat.rangetobase);
              }
              if (localslam::dynamic_diag::enabled() && PAR.Rangetobase_update) {
                localslam::dynamic_diag::Row rng_a = rng_b;
                rng_a.mono_ms = localslam::dynamic_diag::mono_ms_now();
                rng_a.phase = "after";
                localslam::dynamic_diag::snapshot_state(rng_a, x, P, quaternion_corrections_active());
                localslam::dynamic_diag::fill_deltas(rng_a, rng_b);
                localslam::dynamic_diag::push(rng_a);
              }
               //cout << "Range to base: " << dat.rangetobase.range << endl;

            }

            if (dat.data_type != "" || prediction_done == true )
            {
               n_o++;
               NewRobotState_available = true;
            }

    if (meas_time_path && !mctx.rejected && mctx.meas_time.valid) {
      if (mctx.did_propagate && mctx.propagate.success) {
        commit_authoritative_state_time(mctx.meas_time);
      } else if (!consumed_data_type.empty() &&
                 datatype_commits_state_time(consumed_data_type)) {
        commit_authoritative_state_time(mctx.meas_time);
      }
    }

    if (localslam::time_diag::enabled()) {
      const double ms =
        std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - step_t0).count();
      localslam::time_diag::record_stage_ms("ekf_step", ms);
    }

}

//----------------------------------------------------
EKF::PosDeltaApplyResult EKF::Update_pos_with_delta(
  arma::vec::fixed<3> delta_pos, string type)
{
  using localslam::PosUpdateGateParams;
  using localslam::plan_pos_update_apply;

  PosUpdateGateParams gates;
  gates.gs_xy = PAR.GS_xy_update;
  gates.gs_z = PAR.GS_z_update;
  gates.gs_xy_max = PAR.GS_xy_update_max_delta;
  gates.gs_z_max = PAR.GS_z_update_max_delta;
  gates.cl_xy = PAR.CL_xy_update;
  gates.cl_z = PAR.CL_z_update;
  gates.cl_xy_max = PAR.CL_xy_update_max_delta;
  gates.cl_z_max = PAR.CL_z_update_max_delta;

  const auto plan = plan_pos_update_apply(
    delta_pos[0], delta_pos[1], delta_pos[2], type, gates);

  PosDeltaApplyResult out;
  out.applied = plan.any_applied;
  out.applied_dx = plan.applied_dx;
  out.applied_dy = plan.applied_dy;
  out.applied_dz = plan.applied_dz;
  out.reset_pc = plan.reset_pc;

  if (!plan.any_applied) {
    return out;
  }

  if (plan.apply_xy) {
    x[7] = x[7] + plan.applied_dx;
    x[8] = x[8] + plan.applied_dy;
  }
  if (plan.apply_z) {
    x[9] = x[9] + plan.applied_dz;
  }

  for (size_t i = 0; i < FeatsDATA.size(); i++) {
    const int idx_i = FeatsDATA[i].idx_i_state;
    if (plan.apply_xy) {
      x[idx_i] = x[idx_i] + plan.applied_dx;
      x[idx_i + 1] = x[idx_i + 1] + plan.applied_dy;
    }
    if (plan.apply_z) {
      x[idx_i + 2] = x[idx_i + 2] + plan.applied_dz;
    }
  }
  for (size_t i = 0; i < AnchorsDATA.size(); i++) {
    if (plan.apply_xy) {
      AnchorsDATA[i].AnchorState[0] += plan.applied_dx;
      AnchorsDATA[i].AnchorState[1] += plan.applied_dy;
    }
    if (plan.apply_z) {
      AnchorsDATA[i].AnchorState[2] += plan.applied_dz;
    }
  }

  // close_loop: reset CL horizontal uncertainty only when a correction applied.
  if (plan.reset_pc) {
    Pc.zeros();
  }
  // Covariance P is intentionally unchanged (existing behavior).
  // Expose corrected pose on the next snapshot publish (same EKF cycle).
  NewRobotState_available = true;
  return out;
}

EKF::CoherentNavShiftResult EKF::apply_diagnostic_coherent_nav_xy_shift(
  double dx, double dy)
{
  CoherentNavShiftResult out;
  out.cam_x_before = x[7];
  out.cam_y_before = x[8];
  out.dx = dx;
  out.dy = dy;
  x[7] += dx;
  x[8] += dy;
  for (size_t i = 0; i < FeatsDATA.size(); ++i) {
    const int idx_i = FeatsDATA[i].idx_i_state;
    x[idx_i] += dx;
    x[idx_i + 1] += dy;
    FeatsDATA[i].AnchorState[0] += dx;
    FeatsDATA[i].AnchorState[1] += dy;
    FeatsDATA[i].CameraState[0] += dx;
    FeatsDATA[i].CameraState[1] += dy;
  }
  for (size_t i = 0; i < AnchorsDATA.size(); ++i) {
    AnchorsDATA[i].AnchorState[0] += dx;
    AnchorsDATA[i].AnchorState[1] += dy;
    AnchorsDATA[i].CameraState[0] += dx;
    AnchorsDATA[i].CameraState[1] += dy;
  }
  out.applied = true;
  NewRobotState_available = true;
  return out;
}

bool EKF::maybe_apply_lc_test_a1(bool & fired_once)
{
  using localslam::lc_test_a1::Config;
  using localslam::lc_test_a1::should_fire;
  using localslam::lc_test_a1::State;
  if (!PAR.Diagnostic_lc_a1_enabled || fired_once || !initialized) {
    return false;
  }
  Config cfg;
  cfg.enabled = true;
  cfg.dx = PAR.Diagnostic_lc_a1_dx;
  cfg.dy = PAR.Diagnostic_lc_a1_dy;
  cfg.trigger_x = PAR.Diagnostic_lc_a1_trigger_x;
  cfg.trigger_y = PAR.Diagnostic_lc_a1_trigger_y;
  cfg.trigger_radius_m = PAR.Diagnostic_lc_a1_trigger_radius_m;
  cfg.min_travel_x_m = PAR.Diagnostic_lc_a1_min_travel_x_m;
  State st;
  st.fired = fired_once;
  if (!should_fire(st, x[7], x[8], cfg)) {
    return false;
  }
  const auto applied = apply_diagnostic_coherent_nav_xy_shift(cfg.dx, cfg.dy);
  fired_once = true;
  std::fprintf(
    stderr,
    "LC-TEST-A1 coherent nav shift at corner xy=(%.3f,%.3f) dx=%.3f dy=%.3f "
    "feats=%zu anchors=%zu kf_id=%llu\n",
  st.observed_x,
  st.observed_y,
  applied.dx,
  applied.dy,
  FeatsDATA.size(),
  AnchorsDATA.size(),
  static_cast<unsigned long long>(last_generated_keyframe_id()));
  const char * log_dir = std::getenv("GSLAM_LC_TEST_A1_LOG_DIR");
  if (log_dir != nullptr && log_dir[0] != '\0') {
    const auto path = std::string(log_dir) + "/lc_test_a1_inject.json";
    FILE * fh = std::fopen(path.c_str(), "w");
    if (fh != nullptr) {
      std::fprintf(
        fh,
        "{\"observed_x\":%.6f,\"observed_y\":%.6f,\"dx\":%.6f,\"dy\":%.6f,"
        "\"cam_x_before\":%.6f,\"cam_y_before\":%.6f}\n",
        st.observed_x,
        st.observed_y,
        applied.dx,
        applied.dy,
        applied.cam_x_before,
        applied.cam_y_before);
      std::fclose(fh);
    }
  }
  return true;
}

//--------------------------------------
void EKF::SetCompute_Pc_flag(bool state)
{
  Compute_Pc_flag = state;
}

//--------------------------------------
bool EKF::get_ekf_initialized_state()
{
    return initialized;
}
void EKF::set_ekf_initialized_statet(bool state)
{
    initialized = state;
    // A5/A4: on re-init request, drop any pending pre-reset snapshot so the
    // worker cannot publish stale robot/odom/path after clearing outputs.
    if (state == false) {
      use_c1_attitude_measurements_ = false;
      NewRobotState_available = false;
      NewKF_available = false;
      New_KF_cl = false;
      visual_update_executed_ = false;
      // Clear altitude home so a post-reset first sample re-latches (instance
      // state; replaces the former process-static latch that survived reset).
      reset_altitude_home();
      clear_temporal_state();
    }
}
void EKF::set_ekf_visual_update(bool state)
{
    PAR.Visual_update = state;
}

void EKF::set_camera_intrinsics(
  int img_cols,
  int img_rows,
  double fc_u,
  double fc_v,
  double cc_u,
  double cc_v,
  double alpha_c,
  const std::vector<double> & distortions)
{
  PAR.Mono_cam_img_cols = img_cols;
  PAR.Mono_cam_img_rows = img_rows;
  PAR.Mono_cam_fc_u = fc_u;
  PAR.Mono_cam_fc_v = fc_v;
  PAR.Mono_cam_cc_u = cc_u;
  PAR.Mono_cam_cc_v = cc_v;
  PAR.Mono_cam_alpha_c = alpha_c;
  PAR.Mono_cam_distortions = distortions;
  if (PAR.Mono_cam_distortions.size() < 5) {
    PAR.Mono_cam_distortions.resize(5, 0.0);
  }
  cam_parameters.distortions = &PAR.Mono_cam_distortions[0];
  cam_parameters.fc[0] = PAR.Mono_cam_fc_u;
  cam_parameters.fc[1] = PAR.Mono_cam_fc_v;
  cam_parameters.cc[0] = PAR.Mono_cam_cc_u;
  cam_parameters.cc[1] = PAR.Mono_cam_cc_v;
  cam_parameters.alpha_c = PAR.Mono_cam_alpha_c;
} 
//-----------------------------------------
// Rodrigo M. 2022
bool EKF::get_RobotState(arma::vec::fixed<13> &x_r,double &radius_uncertainty)
{
  arma::mat::fixed<13, 13> P_unused;
  return get_RobotStateSnapshot(x_r, P_unused, radius_uncertainty);
}

bool EKF::get_RobotStateSnapshot(
  arma::vec::fixed<13> & x_r,
  arma::mat::fixed<13, 13> & P_r,
  double & radius_uncertainty)
{
  if (NewRobotState_available == true) {
    x_r = x.subvec(0, 12);
    P_r = P(arma::span(0, 12), arma::span(0, 12));
    radius_uncertainty = Cl_radius_uncertainty;
    NewRobotState_available = false;
    return true;
  }
  return false;
}

void EKF::copy_robot_state_and_cov(
  arma::vec::fixed<13> & x_r,
  arma::mat::fixed<13, 13> & P_r) const
{
  x_r = x.subvec(0, 12);
  P_r = P(arma::span(0, 12), arma::span(0, 12));
}
//-----------------------------------------
// Rodrigo M. 2022
LOCALSLAM_DATA EKF::get_lslam_data()
{
  LOCALSLAM_DATA slam_state;
  
  // get robot state
  
  slam_state.Rr2c = Rr2c;
  slam_state.t_c2r = t_c2r;

  arma::mat::fixed<3, 3> Rn2r;
  arma::vec x_pub = x.subvec(0, PAR.Robot_state_size - 1);
  if (quaternion_corrections_active()) {
    if (!localslam::rn2r_from_quaternion_state(x, Rn2r)) {
      Rn2r.eye();
    }
    // Public robot_state layout remains Euler (unused,φ,θ,ψ,…); internal x
    // stays quaternion. Matches pub_robot_state contract.
    const arma::vec::fixed<4> q({x(0), x(1), x(2), x(3)});
    double roll = 0.0, pitch = 0.0, yaw = 0.0;
    if (localslam::euler_from_nav_to_body_quaternion(q, roll, pitch, yaw)) {
      x_pub(0) = 0.0;
      x_pub(1) = roll;
      x_pub(2) = pitch;
      x_pub(3) = yaw;
    }
  } else {
    double Ra2b[9];
    Euler_to_Ra2b_colum_major(x(1), x(2), x(3), Ra2b);
    Rn2r = arma::mat::fixed<3, 3>(Ra2b);
  }
  slam_state.robot_state = arma::conv_to<vec_t>::from(x_pub);
  slam_state.Rn2r = Rn2r;
  slam_state.r_N = x.subvec(7,9); 

  // Clear output accumulators only (LOCALSLAM_DATA). Does not modify live
  // FeatsDATA / AnchorsDATA in the estimator.
  slam_state.map_state.clear();
  slam_state.map_anchors.clear();
  slam_state.matched_img_feats.clear();
  slam_state.unmatched_img_feats.clear();
  slam_state.unmatched_img_anchors.clear();
  slam_state.matched_img_anchors.clear();
  
  for(int i = 0; i < FeatsDATA.size(); i++)
  {
    POINT3d p;
    p.x =  x(FeatsDATA[i].idx_i_state);
    p.y =  x(FeatsDATA[i].idx_i_state + 1);
    p.z =  x(FeatsDATA[i].idx_i_state + 2);
    slam_state.map_state.push_back(p);
    
    if (FeatsDATA[i].predicted == true)
    {
      if(FeatsDATA[i].matched == true )
      {
        POINT3d pm;
        pm.x = FeatsDATA[i].Keypoint.pt.x;
        pm.y = FeatsDATA[i].Keypoint.pt.y;
        slam_state.matched_img_feats.push_back(pm);
      }
      else
      { 
        POINT3d pu;
        pu.x = FeatsDATA[i].PredictedPoint.x;
        pu.y = FeatsDATA[i].PredictedPoint.y;
        slam_state.unmatched_img_feats.push_back(pu);
      }
    }
  }
//-----------------------------------------------
 for(int i = 0; i < AnchorsDATA.size(); i++)
  {   
      POINT3d p;
      p.x =  AnchorsDATA[i].AnchorState[0];
      p.y =  AnchorsDATA[i].AnchorState[1];
      p.z =  AnchorsDATA[i].AnchorState[2];      
      slam_state.map_anchors.push_back(p);

      if (AnchorsDATA[i].predicted == true)
      {
        if(AnchorsDATA[i].matched == true )
        {
          POINT3d pm;
          pm.x = AnchorsDATA[i].Keypoint.pt.x;
          pm.y = AnchorsDATA[i].Keypoint.pt.y;
          slam_state.matched_img_anchors.push_back(pm);
        }
        else
        { 
          POINT3d pu;
          pu.x = AnchorsDATA[i].PredictedPoint.x;
          pu.y = AnchorsDATA[i].PredictedPoint.y;
          slam_state.unmatched_img_anchors.push_back(pu);
        }
      }
  }       

  slam_state.radius_uncertainty =  Cl_radius_uncertainty;
  
  //cout << slam_state.radius_uncertainty << endl;

  return slam_state;
}

//----------------------------------------------------------------
bool EKF::get_KeyFrame(KEYFRAME &KF)
{
  if(NewKF_available == true)
  {
    KF = KF_selected;
    NewKF_available = false;
    return true;
  }
  else
  {
    return false;
  }

}
//--------------------------------------------------------------
bool EKF::get_KeyFrameCL(KEYFRAME &KF)
{
  if(New_KF_cl == true)
  {
    KF = KF_cl;
    New_KF_cl = false;
    return true;
  }
  else
  {
    return false;
  }

}

void EKF::set_reference_identity(
  const slam_identity::UuidBytes & session_id, uint64_t epoch_id)
{
  ref_session_id_ = session_id;
  ref_epoch_id_ = epoch_id;
  next_keyframe_id_ = 1;
  // Drop any buffered KF selected under a previous identity.
  NewKF_available = false;
  New_KF_cl = false;
  visual_update_executed_ = false;
  // TIME-B1: temporal fields must not leak across epochs.
  clear_temporal_state();
}

void EKF::clear_temporal_state()
{
  state_time_ = TimestampNs::Invalid();
  state_time_authoritative_ = false;
  last_consumed_meas_time_ = TimestampNs::Invalid();
  visual_update_executed_ = false;
}

bool EKF::consume_visual_update_executed()
{
  const bool ran = visual_update_executed_;
  visual_update_executed_ = false;
  return ran;
}

void EKF::test_arm_pending_keyframe(const KEYFRAME & kf)
{
  KF_selected = kf;
  NewKF_available = true;
}

bool EKF::uses_timestamp_driven_prediction() const
{
  return localslam::uses_timestamp_driven_estimator(PAR);
}

bool EKF::measurement_time_path_active() const
{
  return uses_timestamp_driven_prediction() && initialized &&
         state_time_authoritative_ && state_time_.valid;
}

void EKF::latch_authoritative_state_time_after_init(const DATA & dat)
{
  const TimestampNs t = data_acquisition_time(dat);
  if (t.valid) {
    initialization_epoch_t0_ns_ = t.ns;
  }
  if (!uses_timestamp_driven_prediction()) {
    return;
  }
  if (!t.valid) {
    return;
  }
  state_time_ = t;
  state_time_authoritative_ = true;
  if (localslam::time_diag::enabled()) {
    localslam::time_diag::record_temporal_b2_authoritative(t.ns);
    localslam::time_diag::record_temporal_b1(
      state_time_authoritative_,
      last_consumed_meas_time_.valid,
      last_consumed_meas_time_.ns);
  }
}

void EKF::commit_authoritative_state_time(const TimestampNs & t)
{
  if (!t.valid) {
    return;
  }
  state_time_ = t;
  if (localslam::time_diag::enabled()) {
    localslam::time_diag::record_temporal_b2_authoritative(t.ns);
    localslam::time_diag::record_temporal_b1(
      state_time_authoritative_,
      last_consumed_meas_time_.valid,
      last_consumed_meas_time_.ns);
  }
}

bool EKF::datatype_commits_state_time(const std::string & data_type) const
{
  if (data_type == "attitude") {
    return PAR.Attitude_update;
  }
  if (data_type == "alt") {
    return PAR.Altitude_update;
  }
  if (data_type == "pos_xy") {
    return external_xy_aiding_active_;
  }
  if (data_type == "speed") {
    return PAR.Speed_update;
  }
  if (data_type == "frame") {
    return PAR.Visual_update;
  }
  if (data_type == "rangetobase") {
    return PAR.Rangetobase_update;
  }
  if (data_type == "odometry_vw") {
    return PAR.Prediction_model == "odometry_vw_robot";
  }
  if (data_type == "odometry_diff") {
    return PAR.Prediction_model == "differential_robot";
  }
  return false;
}

/**
 * Integrate the noise-driven process over dt_total using Pred_dt_max substeps.
 * Callers must reject unsupported gaps (Pred_meas_max_gap_s) on the original
 * interval before invoking this; substeps never hide a discontinuity.
 */
EKF::PhysicalPropagateReport EKF::propagate_physical_interval(double dt_total)
{
  PhysicalPropagateReport rpt;
  rpt.requested_s = dt_total;
  if (!std::isfinite(dt_total) || dt_total <= 0.0) {
    rpt.success = true;
    rpt.integrated_s = 0.0;
    rpt.unaccounted_s = 0.0;
    return rpt;
  }

  if (PAR.Prediction_model != "noise_driven") {
    rpt.success = true;
    rpt.integrated_s = 0.0;
    rpt.unaccounted_s = dt_total;
    return rpt;
  }

  const double dt_max = std::max(PAR.Pred_dt_max, 1e-9);
  constexpr double kRemainEps = 1e-12;
  constexpr int kMaxSubsteps = 2000000;

  localslam::stage_profile::Scoped _sp_pred(
    "prediction_meas_time", static_cast<int>(x.size()));
  double integrated = 0.0;
  for (int guard = 0; integrated + kRemainEps < dt_total; ++guard) {
    if (test_fail_prediction_after_substeps_ >= 0 &&
        rpt.substeps >= test_fail_prediction_after_substeps_) {
      rpt.integrated_s = integrated;
      rpt.unaccounted_s = std::max(0.0, dt_total - integrated);
      rpt.success = false;
      return rpt;
    }
    if (guard >= kMaxSubsteps) {
      rpt.integrated_s = integrated;
      rpt.unaccounted_s = std::max(0.0, dt_total - integrated);
      rpt.success = false;
      return rpt;
    }
    const double remain = dt_total - integrated;
    const double sub = std::min(remain, dt_max);
    if (sub <= 0.0) {
      break;
    }
    if (quaternion_corrections_active()) {
      if (!prediction_quat_nav_to_body_noise_driven(sub)) {
        rpt.integrated_s = integrated;
        rpt.unaccounted_s = std::max(0.0, dt_total - integrated);
        rpt.success = false;
        return rpt;
      }
    } else {
      prediction_euler_noise_driven(sub);
    }
    if (Compute_Pc_flag) {
      prediction_compute_CL_cov(sub);
    }
    integrated += sub;
    rpt.substeps++;
    rpt.max_substep_s = std::max(rpt.max_substep_s, sub);
  }

  rpt.integrated_s = integrated;
  rpt.unaccounted_s = std::max(0.0, dt_total - integrated);
  const double tol = 1e-9 * std::max(1.0, dt_total);
  rpt.success = rpt.unaccounted_s <= tol;
  _sp_pred.substeps = rpt.substeps;
  return rpt;
}

EKF::PhysicalPropagateReport EKF::propagate_physical_interval_for_test(double dt_total)
{
  return propagate_physical_interval(dt_total);
}

void EKF::test_assign_robot_state(
  const arma::vec::fixed<13> & x_r,
  const arma::mat::fixed<13, 13> & P_r)
{
  x.set_size(13);
  P.set_size(13, 13);
  for (arma::uword i = 0; i < 13; ++i) {
    x(i) = x_r(i);
  }
  P = P_r;
}

void EKF::test_assign_full_state(const arma::vec & x_full, const arma::mat & P_full)
{
  x = x_full;
  P = P_full;
}

void EKF::test_copy_full_state(arma::vec & x_full, arma::mat & P_full) const
{
  x_full = x;
  P_full = P;
}

void EKF::test_invoke_noise_driven_prediction(double delta_t)
{
  prediction_euler_noise_driven(delta_t);
}

bool EKF::test_invoke_quat_nav_to_body_prediction(double delta_t)
{
  return prediction_quat_nav_to_body_noise_driven(delta_t);
}

void EKF::test_enable_quaternion_correction_hooks()
{
  // Locks Quaternion for aux/attitude correction normalize without opening the
  // operational readiness gate (production still refuses quaternion config).
  attitude_session_.lock(localslam::AttitudeRepresentation::Quaternion);
}

bool EKF::test_invoke_quat_nav_to_body_attitude_update(ATT & att)
{
  return Attitude_quat_nav_to_body_Update(att);
}

bool EKF::test_invoke_quat_nav_to_body_attitude_update_from_quat(
  const arma::vec::fixed<4> & q_meas_n2b)
{
  return Attitude_quat_nav_to_body_Update_from_quat(q_meas_n2b);
}

bool EKF::test_system_init_quat_mode0(DATA & dat)
{
  return system_init_quat_mode0(dat);
}

bool EKF::test_system_init_quat_c1(
  DATA & dat, const arma::vec::fixed<4> & q_n2b,
  double east_mps, double north_mps)
{
  return system_init_quat_c1(dat, q_n2b, east_mps, north_mps);
}

bool EKF::test_invoke_altitude_update(ALT & alt)
{
  return Altitude_update(alt);
}

bool EKF::test_quaternion_corrections_active() const
{
  return quaternion_corrections_active();
}

void EKF::test_invoke_speed_update_nav_euler(SPD & spd)
{
  Speed_Update_nav_euler(spd);
}

void EKF::test_invoke_rangetobase_update(RANGETOBASE & rangetobase)
{
  Rangetobase_update(rangetobase);
}

void EKF::test_seed_matched_xyz_feature(
  const arma::vec::fixed<3> & landmark_xyz,
  const cv::Point2f & predicted_uv,
  const cv::Point2f & matched_uv)
{
  FEAT f{};
  f.idx_i_state = 13;
  f.idx_f_state = 15;
  f.PredictedPoint = predicted_uv;
  f.MatchedPoint = matched_uv;
  f.matched = true;
  f.predicted = true;
  f.AnchorState = landmark_xyz;  // unused for feats; keep defined
  FeatsDATA.clear();
  FeatsDATA.push_back(f);
  if (static_cast<int>(x.n_elem) >= 16) {
    x.subvec(13, 15) = landmark_xyz;
  }
}

void EKF::test_clear_visual_features()
{
  FeatsDATA.clear();
  AnchorsDATA.clear();
}

void EKF::test_invoke_visual_feats_wo_val()
{
  Visual_update_feats_WO_val_e();
}

void EKF::test_invoke_visual_with_val()
{
  Visual_update_With_val_e();
}

void EKF::test_set_visual_attitude_update(bool enabled)
{
  PAR.Visual_update_attitude_update = enabled;
}

void EKF::test_set_camera_extrinsics(
  const arma::mat::fixed<3, 3> & Rr2c_in,
  const arma::vec::fixed<3> & t_c2r_in,
  const CAM & cam_in)
{
  Rr2c = Rr2c_in;
  t_c2r = t_c2r_in;
  cam_parameters = cam_in;
}

bool EKF::test_augment_horizontal_landmark(
  const cv::Point2d & uvd, double range_eff, double sig_depth)
{
  const arma::vec x_backup = x;
  const arma::mat P_backup = P;

  arma::mat::fixed<3, 3> Rc2r = Rr2c.t();
  const bool use_q = quaternion_corrections_active();

  arma::mat::fixed<3, 3> Rn2r;
  if (use_q) {
    if (!localslam::rn2r_from_quaternion_state(x, Rn2r)) {
      return false;
    }
  } else {
    double Ra2b[9];
    Euler_to_Ra2b_colum_major(x(1), x(2), x(3), Ra2b);
    Rn2r = arma::mat::fixed<3, 3>(Ra2b);
  }
  arma::mat::fixed<3, 3> Rr2n = Rn2r.t();
  arma::mat Rc2n = Rr2n * Rc2r;
  arma::mat::fixed<3, 2> dhc;
  arma::vec::fixed<3> hc =
    Inverse_projection_model(uvd, 1, false, cam_parameters, dhc);
  arma::vec::fixed<3> hn = Rc2n * hc;
  arma::vec::fixed<3> m = hn / arma::norm(hn);
  arma::vec::fixed<3> vn = Rc2n * arma::vec::fixed<3>({0, 0, 1});
  double lambda = 0.0;
  if (!range_horizontal_plane_lambda(m, vn, range_eff, &lambda)) {
    return false;
  }
  arma::vec::fixed<3> new_yi = lambda * m + (Rr2n * t_c2r + x.subvec(7, 9));
  if (!new_yi.is_finite()) {
    return false;
  }

  const int old_x_size = static_cast<int>(x.n_elem);
  x.resize(old_x_size + 3);
  const int new_x_size = static_cast<int>(x.n_elem);
  x.subvec(old_x_size, new_x_size - 1) = new_yi;

  arma::mat::fixed<3, 13> dy_dx;
  arma::mat::fixed<3, 3> dy_duvr;
  Jac_visual_init_feat_wr_horizontal(
    uvd, x, cam_parameters, Rc2r, t_c2r, range_eff, dy_dx, dy_duvr, use_q);
  if (!dy_dx.is_finite() || arma::accu(arma::abs(dy_dx)) < 1e-30) {
    x = x_backup;
    P = P_backup;
    return false;
  }

  arma::mat dh_dx = arma::zeros(3, old_x_size);
  dh_dx(arma::span(0, 2), arma::span(0, 12)) = dy_dx;
  arma::mat::fixed<3, 3> Ry;
  Ry.zeros();
  Ry(0, 0) = std::pow(PAR.Sigma_cam_uv, 2);
  Ry(1, 1) = std::pow(PAR.Sigma_cam_uv, 2);
  Ry(2, 2) = std::pow(sig_depth, 2);
  arma::mat dh_dxP = dh_dx * P_backup;
  arma::mat::fixed<3, 3> Py =
    dh_dxP(arma::span(0, 2), arma::span(0, 12)) * dy_dx.t() +
    dy_duvr * Ry * dy_duvr.t();

  P = P_backup;
  P.resize(new_x_size, new_x_size);
  P(arma::span(old_x_size, new_x_size - 1),
    arma::span(old_x_size, new_x_size - 1)) = Py;
  P(arma::span(old_x_size, new_x_size - 1), arma::span(0, old_x_size - 1)) =
    dh_dxP;
  P(arma::span(0, old_x_size - 1), arma::span(old_x_size, new_x_size - 1)) =
    dh_dxP.t();

  FEAT feat{};
  feat.feat_type = "XYZ";
  feat.idx_i_state = old_x_size;
  feat.idx_f_state = new_x_size - 1;
  feat.CameraState = x.subvec(7, 9);
  feat.matched = false;
  feat.predicted = false;
  FeatsDATA.push_back(feat);
  return true;
}

bool EKF::regular_cycle_is_due(const TimestampNs & logical_time) const
{
  if (!measurement_time_path_active() || !logical_time.valid) {
    return false;
  }
  if (logical_time.ns <= state_time_.ns) {
    return false;
  }
  const double dt_avail =
    timestamp_delta_seconds(logical_time, state_time_);
  if (!std::isfinite(dt_avail) || dt_avail <= 0.0) {
    return false;
  }
  if (PAR.Max_freq_output <= 0) {
    return false;
  }
  const double dt_nominal =
    1.0 / static_cast<double>(PAR.Max_freq_output);
  return dt_avail + 1e-12 >= dt_nominal;
}

EKF::NominalPhysicalPredictResult EKF::propagate_authoritative_state_to_time(
  const TimestampNs & target_time)
{
  NominalPhysicalPredictResult r;
  if (!measurement_time_path_active()) {
    r.skipped_not_initialized = true;
    return r;
  }
  if (!target_time.valid) {
    r.skipped_invalid_clock = true;
    if (localslam::time_diag::enabled()) {
      localslam::time_diag::record_meas_b3e_invalid_logical_clock();
    }
    return r;
  }
  if (target_time.ns < state_time_.ns) {
    r.skipped_backward_clock = true;
    if (localslam::time_diag::enabled()) {
      localslam::time_diag::record_meas_b3e_skipped_not_due();
    }
    return r;
  }
  if (target_time.ns == state_time_.ns) {
    r.skipped_not_due = true;
    if (localslam::time_diag::enabled()) {
      localslam::time_diag::record_meas_b3e_skipped_not_due();
    }
    return r;
  }

  const double dt_step =
    timestamp_delta_seconds(target_time, state_time_);
  if (!std::isfinite(dt_step) || dt_step <= 0.0) {
    r.skipped_invalid_clock = true;
    return r;
  }
  if (dt_step > PAR.Pred_meas_max_gap_s + 1e-12) {
    r.skipped_gap_too_large = true;
    if (localslam::time_diag::enabled()) {
      localslam::time_diag::record_meas_b3e_skipped_gap_too_large();
    }
    return r;
  }

  // LSLAM-PERF-I3a: back up prediction write-set only (robot + Prr/Prm/Pmr + Pc).
  PredictionRollbackBackup before;
  {
    localslam::stage_profile::Scoped _sp_bak(
      "prediction_backup", static_cast<int>(x.size()));
    before = capture_prediction_rollback(x, P, Pc);
  }
  r.applied_dt_s = dt_step;
  r.propagate = propagate_physical_interval(dt_step);
  if (!r.propagate.success) {
    {
      localslam::stage_profile::Scoped _sp_rst(
        "prediction_restore", static_cast<int>(x.size()));
      restore_prediction_rollback(x, P, Pc, before);
    }
    r.skipped_propagation_failed = true;
    if (localslam::time_diag::enabled()) {
      localslam::time_diag::record_meas_b3e_prediction_only_failure();
    }
    return r;
  }

  commit_authoritative_state_time(target_time);
  r.executed = true;
  if (localslam::time_diag::enabled()) {
    localslam::time_diag::record_meas_b3e_prediction_only_propagation(
      r.propagate.requested_s,
      r.propagate.integrated_s,
      r.propagate.substeps,
      r.propagate.max_substep_s);
  }
  return r;
}

EKF::NominalPhysicalPredictResult EKF::run_cycle_physical_prediction(
  const TimestampNs & logical_cap)
{
  NominalPhysicalPredictResult r;
  if (!measurement_time_path_active()) {
    r.skipped_not_initialized = true;
    return r;
  }
  if (!logical_cap.valid) {
    r.skipped_invalid_clock = true;
    if (localslam::time_diag::enabled()) {
      localslam::time_diag::record_meas_b3e_invalid_logical_clock();
    }
    return r;
  }
  if (logical_cap.ns < state_time_.ns) {
    r.skipped_backward_clock = true;
    if (localslam::time_diag::enabled()) {
      localslam::time_diag::record_meas_b3e_skipped_not_due();
    }
    return r;
  }
  if (!regular_cycle_is_due(logical_cap)) {
    r.skipped_not_due = true;
    if (localslam::time_diag::enabled()) {
      localslam::time_diag::record_meas_b3e_skipped_not_due();
    }
    return r;
  }

  const double dt_avail =
    timestamp_delta_seconds(logical_cap, state_time_);
  if (!std::isfinite(dt_avail) || dt_avail <= 0.0) {
    r.skipped_invalid_clock = true;
    return r;
  }
  if (dt_avail > PAR.Pred_meas_max_gap_s + 1e-12) {
    r.skipped_gap_too_large = true;
    if (localslam::time_diag::enabled()) {
      localslam::time_diag::record_meas_b3e_skipped_gap_too_large();
    }
    return r;
  }
  return propagate_authoritative_state_to_time(logical_cap);
}

EKF::MeasStepContext EKF::run_measurement_time_prediction(DATA & dat)
{
  MeasStepContext ctx;
  if (dat.data_type.empty() || dat.data_type == "null") {
    return ctx;
  }

  ctx.meas_time = data_acquisition_time(dat);
  const char * modality = dat.data_type.c_str();
  if (!ctx.meas_time.valid) {
    ctx.rejected = true;
    ctx.reject_reason = "invalid_timestamp";
    if (localslam::time_diag::enabled()) {
      localslam::time_diag::record_meas_time_invalid(modality);
    }
    return ctx;
  }

  if (!state_time_.valid) {
    ctx.rejected = true;
    ctx.reject_reason = "state_time_unavailable";
    return ctx;
  }

  if (ctx.meas_time.ns < state_time_.ns) {
    ctx.rejected = true;
    ctx.reject_reason = "late_measurement";
    if (localslam::time_diag::enabled()) {
      localslam::time_diag::record_meas_time_late(modality);
    }
    return ctx;
  }

  if (ctx.meas_time.ns == state_time_.ns) {
    ctx.equal_timestamp = true;
    if (localslam::time_diag::enabled()) {
      localslam::time_diag::record_meas_time_equal();
    }
    return ctx;
  }

  const double dt =
    timestamp_delta_seconds(ctx.meas_time, state_time_);
  if (!std::isfinite(dt) || dt <= 0.0) {
    ctx.rejected = true;
    ctx.reject_reason = "invalid_timestamp";
    if (localslam::time_diag::enabled()) {
      localslam::time_diag::record_meas_time_invalid(modality);
    }
    return ctx;
  }

  if (dt > PAR.Pred_meas_max_gap_s) {
    ctx.rejected = true;
    ctx.reject_reason = "gap_too_large";
    if (localslam::time_diag::enabled()) {
      localslam::time_diag::record_meas_time_gap_reject(modality);
      localslam::time_diag::record_meas_time_first_gap_failure(
        modality,
        ctx.meas_time.ns,
        ctx.meas_time.to_ms(),
        dat.time,
        state_time_.ns,
        dt,
        PAR.Pred_meas_max_gap_s);
    }
    return ctx;
  }

  ctx.did_propagate = true;
  // LSLAM-PERF-I3a: write-set backup (robot + Prr/Prm/Pmr + Pc); Pmm/landmarks stay.
  PredictionRollbackBackup before;
  {
    localslam::stage_profile::Scoped _sp_bak(
      "prediction_backup", static_cast<int>(x.size()));
    before = capture_prediction_rollback(x, P, Pc);
  }
  ctx.propagate = propagate_physical_interval(dt);
  if (!ctx.propagate.success) {
    localslam::stage_profile::Scoped _sp_rst(
      "prediction_restore", static_cast<int>(x.size()));
    restore_prediction_rollback(x, P, Pc, before);
  }
  if (localslam::time_diag::enabled()) {
    localslam::time_diag::record_meas_time_propagation(
      ctx.propagate.requested_s,
      ctx.propagate.integrated_s,
      ctx.propagate.substeps,
      ctx.propagate.max_substep_s,
      ctx.propagate.unaccounted_s,
      ctx.propagate.success);
    if (ctx.propagate.success) {
      localslam::time_diag::record_meas_time_last_prop_success(
        modality, ctx.meas_time.ns);
    }
  }
  if (!ctx.propagate.success) {
    ctx.rejected = true;
    ctx.reject_reason = "propagation_failed";
    if (localslam::time_diag::enabled()) {
      localslam::time_diag::record_meas_time_propagation_failure();
    }
  }
  return ctx;
}

void EKF::note_consumed_measurement_time(const DATA & dat)
{
  last_consumed_meas_time_ = data_acquisition_time(dat);
  if (!uses_timestamp_driven_prediction()) {
    state_time_authoritative_ = false;
  }
  if (localslam::time_diag::enabled()) {
    localslam::time_diag::record_temporal_b1(
      state_time_authoritative_,
      last_consumed_meas_time_.valid,
      last_consumed_meas_time_.ns);
  }
}

void EKF::stamp_keyframe_identity(KEYFRAME & kf, FRAME * frame, uint8_t stream)
{
  kf.session_id = ref_session_id_;
  kf.epoch_id = ref_epoch_id_;
  kf.keyframe_id = next_keyframe_id_++;
  kf.stream = stream;
  if (frame != nullptr && frame->time > 0) {
    kf.source_time_ms = frame->time;
    kf.source_stamp_valid = true;
  } else {
    kf.source_time_ms = 0;
    kf.source_stamp_valid = false;
  }
}

//-------------------------------------------------------------------
void EKF::Store_info(double time)
{
  int n_feats = FeatsDATA.size();
  int n_anchors = AnchorsDATA.size();
  store.n_feats_per_frame.first.push_back(time);
  store.n_feats_per_frame.second.push_back(n_feats);
  store.n_anchors_per_frame.first.push_back(time);
  store.n_anchors_per_frame.second.push_back(n_anchors);
}
