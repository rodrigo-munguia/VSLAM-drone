#include "ekf.hpp"
#include "attitude_measurement_noise.hpp"
#include "ekf_quat_attitude.hpp"
#include "dynamic_diag.hpp"
#include <iomanip>
#include "../../common/Transforms/Ra2b_TO_Quat_a2b.hpp"
#include "../../common/Transforms/Euler_to_Ra2b.hpp"
#include "../../common/Transforms/AngleWrap.hpp"
#include "../../common/Transforms/quaternion_math.hpp"

/*
% Initial States ***************************************************
% x meaning
% index  0    1   2    3   4   5   6    7  8  9  10  11  12  
%       null phi theta psi w_x w_y w_z  x  y  z  v_x v_y v_z 
% Attitude states
% x(0) not used
% x(1:3)=   [phi theta psi] -> roll, pitch, and yaw of the robot
% x(4:6)=   [w_x w_y w_z ] ->  vel rotation in the body frame
% Position states
% x(7:9)= [x  y  z]  ->  Position in the navigation coordinate frame
% (navigation to camera)
% x(10:12)= [v_x v_y v_z]  -> Velocity in body coordinate frame.
*/
void EKF::Attitude_euler_Update(ATT &att)
{

    double phi = att.roll; 
    double theta = att.pitch;
    // Mode 0: init-relative yaw. Modes 1/2 (C1): absolute internal AHRS yaw.
    const double psi = use_c1_attitude_measurements_ ? att.yaw : (att.yaw - yaw_at_home);

    arma::vec::fixed<3> z;  //  measurement vector    
      z[0] = phi;
      z[1] = theta;
      z[2] = psi;       
    
      arma::vec::fixed<3> h;  // prediction vector
      h[0] = x[1];
      h[1] = x[2];
      h[2] = x[3];
     
      // For debug
      //cout << "z: " << z[0] << " " << z[1] << " " << z[2] << endl;
      //cout << "h: " << h[0] << " " << h[1] << " " << h[2]  << endl;
      
      
      arma::mat H;      
      int x_len = x.size();
      H.resize(3,x_len);
      arma::mat::fixed<3,3> de_de = arma::mat(3,3,arma::fill::eye);
      H(arma::span(0,2),arma::span(1,3)) = de_de;
      
      double vs_rp = 0.0;
      double vs_pitch = 0.0;
      double vs_yaw = 0.0;
      localslam::euler_attitude_R_variances(
        PAR.Sigma_att_update, PAR.Sigma_att_yaw_update, vs_rp, vs_pitch, vs_yaw);
      arma::mat::fixed<3,3> R;
      R.zeros();
              R(0,0) = vs_rp;
              R(1,1) = vs_pitch;
              R(2,2) = vs_yaw;
              
              arma::mat H_P = H*P;
              
              arma::mat S = H_P*H.t() + R; // Innovation matrix
                      
              arma::mat K = P*H.t()*arma::inv(S); // Kalman gain
              
              const arma::vec::fixed<3> raw_innovation = z - h;
              arma::vec::fixed<3> inov = raw_innovation;
              // Roll and yaw are periodic. Keep the predicted Euler state continuous
              // and take the shortest residual across a branch cut.
              inov(0) = std::remainder(inov(0), 2.0 * M_PI);
              inov(2) = std::remainder(inov(2), 2.0 * M_PI);

              arma::vec K_inov = K*inov;
              if (localslam::dynamic_diag::enabled()) {
                std::lock_guard<std::mutex> lock(localslam::dynamic_diag::mu());
                static std::ofstream trace(
                  std::string(localslam::dynamic_diag::path()) + ".attitude.csv");
                if (trace) {
                  static bool header = false;
                  if (!header) {
                    trace << "measurement_ns,state_ns,z_roll,z_pitch,z_yaw,h_roll,h_pitch,h_yaw,"
                          << "raw_roll,raw_pitch,raw_yaw,used_roll,used_pitch,used_yaw,"
                          << "dx,dy,dz,dvx,dvy,dvz,position_gain_row_major,velocity_gain_row_major\n";
                    header = true;
                  }
                  trace << std::setprecision(17)
                        << (att.time_ns.valid ? att.time_ns.ns : att.time * 1000000LL)
                        << ',' << state_time().ns;
                  for (const auto & values : {z, h, raw_innovation, inov}) {
                    for (double value : values) {
                      trace << ',' << value;
                    }
                  }
                  for (arma::uword row = 7; row < 13; ++row) {
                    trace << ',' << K_inov(row);
                  }
                  for (arma::uword row = 7; row < 13; ++row) {
                    trace << (row == 7 || row == 10 ? ',' : ' ')
                          << K(row,0) << ' ' << K(row,1) << ' ' << K(row,2);
                  }
                  trace << '\n';
                  trace.flush();
                }
              }
              
              /*
              // for debug              
              cout << "P norm a " << arma::norm(P) << endl;
              cout << "x norm a " << arma::norm(x) << endl;              
              cout << R << endl;
              cout << H_P*H.t() << endl;
              cout << inv(S) << endl;
              cout << K*(inov) << endl;
              */

              P = P - K*H_P;  // System Covariance matrix update                              

              x = x + K_inov;  // System vector update
              

              

    

}


//------------------------------------------------------------------------------------------------
/*
% Initial States ***************************************************
% x meaning
% index  0  1  2  3  4   5   6   7  8  9  10  11  12  
%       q1 q2 q3 q4 w_x w_y w_z  x  y  z  v_x v_y v_z 
% Attitude states
% x(0:3)=   [q1 q2 q3 q4] -> quaternion orientation  (navigation to camera)
% x(4:6)=   [w_x w_y w_z ] ->  vel rotation in the body frame
% Position states
% x(7:9)= [x  y  z]  ->  Position in the navigation coordinate frame
% (navigation to camera)
% x(10:12)= [v_x v_y v_z]  -> Velocity in navigation coordinate frame.*/

bool EKF::quaternion_corrections_active() const
{
  return attitude_session_.locked() &&
         attitude_session_.representation() ==
           localslam::AttitudeRepresentation::Quaternion;
}

bool EKF::apply_post_correction_quaternion_normalization()
{
  if (!quaternion_corrections_active()) {
    return true;
  }
  return localslam::normalize_quaternion_state_covariance(x, P);
}

bool EKF::Attitude_quat_nav_to_body_Update_from_quat(
  const arma::vec::fixed<4> & q_meas_n2b)
{
  // Snapshot for rollback on failure (no partial state).
  const arma::vec x_backup = x;
  const arma::mat P_backup = P;

  arma::vec::fixed<4> q_meas;
  if (!common::quat_normalize(q_meas_n2b, q_meas)) {
    return false;
  }

  if (x.n_elem < 4 || !x.is_finite() || !P.is_finite()) {
    return false;
  }
  const arma::vec::fixed<4> q_ref = x.subvec(0, 3);

  arma::vec::fixed<4> q_aligned;
  if (!localslam::prepare_aligned_attitude_measurement(q_meas, q_ref, q_aligned)) {
    return false;
  }

  arma::mat::fixed<3, 3> R_theta;
  if (!localslam::build_attitude_R_theta_from_euler_sigmas(
        PAR.Sigma_att_update, PAR.Sigma_att_yaw_update, R_theta)) {
    return false;
  }
  arma::mat::fixed<3, 3> R_obs;
  if (!localslam::transform_attitude_observation_covariance(
        q_ref, q_aligned, R_theta, R_obs)) {
    return false;
  }

  arma::vec::fixed<3> h;
  if (!localslam::predicted_attitude_observation_nav_to_body(q_ref, q_ref, h)) {
    return false;
  }
  const arma::vec::fixed<3> z =
    localslam::relative_quaternion_observation_nav_to_body(q_ref, q_aligned);
  const arma::vec::fixed<3> inov = z - h;

  arma::mat H;
  if (!localslam::attitude_observation_jacobian_nav_to_body(x, q_ref, H)) {
    return false;
  }

  arma::mat H_P = H * P;
  arma::mat S = H_P * H.t() + R_obs;
  arma::mat K;
  try {
    K = P * H.t() * arma::inv(S);
  } catch (...) {
    x = x_backup;
    P = P_backup;
    return false;
  }
  if (!K.is_finite()) {
    x = x_backup;
    P = P_backup;
    return false;
  }

  // Existing LocalSLAM covariance update (not Joseph).
  P = P - K * H_P;
  x = x + K * inov;

  if (!localslam::normalize_quaternion_state_covariance(x, P)) {
    x = x_backup;
    P = P_backup;
    return false;
  }
  return true;
}

bool EKF::Attitude_quat_nav_to_body_Update(ATT &att)
{
  const double phi = att.roll;
  const double theta = att.pitch;
  const double psi =
    use_c1_attitude_measurements_ ? att.yaw : (att.yaw - yaw_at_home);

  // Measurement as nav→body DCM → q (same Euler_to_Ra2b = Rn2r convention as A3).
  double Ra2b[9];
  Euler_to_Ra2b_colum_major(phi, theta, psi, Ra2b);
  const arma::mat::fixed<3, 3> Rn2r(Ra2b);
  arma::vec::fixed<4> q_meas;
  if (!common::rotation_matrix_to_quaternion(Rn2r, q_meas)) {
    return false;
  }
  return Attitude_quat_nav_to_body_Update_from_quat(q_meas);
}

// LEGACY QUARANTINE (LSLAM-QUAT-A1/A2): inactive 4-vector quaternion attitude
// update. Do not dispatch from Attitude_representation=quaternion. Use
// Attitude_quat_nav_to_body_Update (LSLAM-QUAT-A4) instead.
void EKF::Attitude_quat_Update(ATT &att)
{
    
    static double last_qz = 0;
    static double last_qy = 0;
    static double last_qx = 0;

     arma::vec::fixed<4> z;  // quat measurement
    
    double axis_x = att.roll; 
    double axis_y = att.pitch;
    double axis_z =
      use_c1_attitude_measurements_ ? att.yaw : (att.yaw - yaw_at_home);
    AngleWrap(axis_z);
      
    //cout << "axis_x: " << axis_x << " axis_y: " << axis_y << " axis_z:" << axis_z << endl;
        
    double Ra2b[9];
    Euler_to_Ra2b_colum_major(axis_x, axis_y, axis_z, Ra2b);
    double q_z[4];
    Ra2b_TO_Quat_a2b(Ra2b,q_z);
    
    bool ekf_update = true;
    if(((q_z[1] > 0)&&(last_qx <0))||((q_z[1] < 0)&&(last_qx >0)))
    {
    // if change of sign in z axis, force update
      x[0] = q_z[0];
      x[1] = q_z[1];  
      x[2] = q_z[2];    
      x[3] = q_z[3];  
      ekf_update = false;
    }
    if(((q_z[2] > 0)&&(last_qy <0))||((q_z[2] < 0)&&(last_qy >0)))
    {
    // if change of sign in z axis, force update
      x[0] = q_z[0];
      x[1] = q_z[1];  
      x[2] = q_z[2];    
      x[3] = q_z[3];
      ekf_update = false;  
    }
    if(((q_z[3] > 0)&&(last_qz <0))||((q_z[3] < 0)&&(last_qz >0)))
    {
    // if change of sign in z axis, force update
      x[0] = q_z[0];
      x[1] = q_z[1];  
      x[2] = q_z[2];    
      x[3] = q_z[3];
      ekf_update = false;  
    }
    last_qx = q_z[1];
    last_qy = q_z[2];
    last_qz = q_z[3];
    
    
    
    //if(ekf_update == true)
    //{ 
      
      // vector measurement
      z[0] = q_z[0];
      z[1] = q_z[1];
      z[2] = q_z[2];
      z[3] = q_z[3];
       
    
      arma::vec::fixed<4> h;  // quat prediction
      h[0] = x[0];
      h[1] = x[1];
      h[2] = x[2];
      h[3] = x[3];

      cout << "q_z: " << z[0] << " " << z[1] << " " << z[2] << " " << z[3] << endl;

      cout << "q_h: " << h[0] << " " << h[1] << " " << h[2] << " " << h[3] << endl;

      int x_len = x.size();
      arma::mat H;
      // Form jacobian
      H.resize(4,x_len);
      arma::mat::fixed<4,4> dq_dq = arma::mat(4,4,arma::fill::eye);
      H(arma::span(0,3),arma::span(0,3)) = dq_dq;

      // Quaternion attitude path is not production (Euler init/update is). Do not
      // map Euler-axis Sigma_att_yaw_update onto quaternion component variances.
      double vs = PAR.Sigma_att_update*PAR.Sigma_att_update;
      
      arma::mat::fixed<4,4> R;
      R.zeros();
              R(0,0) = vs;
              R(1,1) = vs;
              R(2,2) = vs;
              R(3,3) = vs;
              
              arma::mat H_P = H*P;
              
              arma::mat S = H_P*H.t() + R; // Innovation matrix
                      
              arma::mat K = P*H.t()*arma::inv(S); // Kalman gain
             
              P = P - K*H_P;  // System Covariance matrix update     
                
              arma::vec::fixed<4> inov = z - h;                

              x = x + K*(inov);  // System vector update               
              
              //cout << "sigma: " << PAR.Sigma_att_update << endl;
              //cout << P*H.t() << endl;
              //cout << arma::inv(S) << endl;
              //cout << K << endl;
              cout << K*(inov) << endl;
   // }             

}    