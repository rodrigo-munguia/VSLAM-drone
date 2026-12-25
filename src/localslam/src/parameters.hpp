/*---------------------------------------------------
Rodrigo Munguía 2021.

System parameters
-----------------------------------------------------
*/
#include <string>
#include <armadillo>

#ifndef PARAMETERS_H
#define PARAMETERS_H

using namespace std;



struct parameters
{
    
    string Data_origin;
    double x_vel_run_time;

    // A1: "legacy" uses custom interfaces topics; "standard" uses remappable
    // sensor_msgs / geometry_msgs / mavros_msgs inputs for migrated modalities.
    string Sensor_input_mode;
    // A9: "derived_altitude" (mavros Altitude) | "fluid_pressure" (FluidPressure).
    // Exclusive — no fusion / fallback between sources.
    string Altitude_input_mode;

    // A2: nav_msgs/Odometry frame ids (pose in parent, twist in child).
    string Odometry_frame_id;
    string Odometry_child_frame_id;

    // A4: max poses retained in ~/path (oldest dropped).
    int Path_max_poses;

    // A8: "yaml" uses Mono_cam_* parameters; "camera_info" uses sensor_msgs/CameraInfo.
    // No silent merge/fallback between sources.
    string Calibration_source;
    // A8: when Calibration_source=camera_info — "raw" maps K+D; "rectified" maps P, D=0.
    string Camera_info_image_path;
    // A8: max Image messages held while waiting for first valid CameraInfo (oldest dropped).
    int Camera_info_waiting_image_bound;
    // A8: expected optical frame_id (empty = do not enforce match with Image).
    string Camera_info_expected_frame_id;
    // A9: CameraInfo subscription reliability ("reliable" | "best_effort");
    // durability remains volatile (not transient_local).
    string Camera_info_qos_reliability;

    // A9 FluidPressure → relative altitude (ISA troposphere).
    // Pressure_reference_policy: only "first_valid" in this slice.
    string Pressure_reference_policy;
    double Pressure_t0_K;           // ISA sea-level T used in closed form
    double Pressure_min_Pa;
    double Pressure_max_Pa;
    // +up lever arm body-origin → pressure sensor [m]; 0 = treat as body height.
    double Pressure_z_lever_arm_m;
    string Pressure_expected_frame_id;  // empty = do not enforce
    int Pressure_waiting_bound;         // bound pre-reference discards log only

    int Robot_state_size;   
    
    // initial conditions
    double Robot_init_x;
    double Robot_init_y;
    double Robot_init_z;
    double Robot_init_roll;
    double Robot_init_pitch;
    double Robot_init_yaw;

    // VSLAM-LS-INIT-A2/A3: legacy_instant | historical_attitude | navigation_aided (A4+)
    string Initialization_mode;
    double Initialization_attitude_history_s;
    int Initialization_attitude_history_min_samples;
    double Initialization_attitude_max_age_s;
    // A3/A4 — Mode 2 external XY history
    double Initialization_xy_history_s;
    int Initialization_xy_history_min_samples;
    double Initialization_xy_max_age_s;
    // A4 — handover: fixed_duration | external_command
    string Initialization_handover_policy;
    double Initialization_aiding_duration_s;

    // Attitude representation: "quaternion" (default) | "euler".
    // Selected before estimator init; fixed for the session.
    // No silent fallback between representations. Quaternion requires
    // Prediction_model=noise_driven (see validate_prediction_configuration).
    string Attitude_representation{"quaternion"};

    // prediction
    // noise_driven (timing architecture complete) |
    // differential_robot, odometry_vw_robot (kept; need timing-architecture update)
    string Prediction_model;
    /** Max noise-driven integration substep [s]; not a discarded-time cap. */
    double Pred_dt_max;
    /** Reject / abort when the unsupported physical gap exceeds this [s]. */
    double Pred_meas_max_gap_s;
    /** Intentional attitude decimation at ingress (acquisition-time interval). */
    double Attitude_meas_min_interval_ms;
    /** Maximum regular-cycle and odometry publication frequency [Hz]. */
    int Max_freq_output;
    /** Lag of estimation horizon behind ROS logical time [s]; 0 = no delay. */
    double Estimation_delay_s;
    /** cv::setNumThreads at init; 0 = OpenCV default; production default 1. */
    int OpenCV_num_threads;
    double Sigma_w;    
    double Sigma_a;        
    double Tau_r;
    double Tau_p;

    // Differential robot prediction parameters
    double Robot_diff_Sigma_w;
    double Robot_diff_Delta_t;
    double Robot_diff_wheels_radius;
    double Robot_diff_wheels_distance;
    double Robot_diff_angular_vel_To_tics_factor;

    // Mobile robot, linear and angular velocity odeometry
    double Robot_Sigma_v;
    double Robot_Sigma_w;
    double Robot_odo_delta_t;
    
    // Updates
    bool Attitude_update;
    bool Altitude_update;
    bool Speed_update;
    bool Visual_update;
    bool GPS_update;
    bool Rangetobase_update;

    // attitude update (Euler R = diag(σ², σ², σ_yaw²); σ_yaw inherits σ if unset)
    double Sigma_att_update;
    double Sigma_att_yaw_update;
    // Speed update
    double Sigma_spd_update;
    arma::mat::fixed<3,3> Rot_spd_2_r;
    // Altitude update
    double Sigma_alt_update;
    // A3 — External horizontal position update (Mode 2 aiding; provisional σ)
    double Sigma_position_update_xy;
    // Range to base update noise
    double Sigma_range_update;
    int Alt_h_2_d;

    // Features initialization method
    string Visual_init_feats_method;
    double Visual_init_initial_depth;
    
    // Visual updates
    double Sigma_cam_uv;  // (pixels) camera measurement noise standard deviation (features)
    double Sigma_cam_uv_anchors;  // (pixels) camera measurement noise standard deviation (anchors)
    double Sigma_cam_initial_depth_range; // uncertanty (m) for initial hypotheses of depth for visual features with "range"
    double Sigma_cam_initial_depth_WOrange; // uncertanty (m) for initial hypotheses of depth for visual features without "range"

    // Range sensor
    double Range_sensor_offset; // offset for range measurements
    double Range_sensor_max_range_pattern; // max range of pattern, from sensor beam pattern
    double Range_sensor_max_r_max; // maximun radius of elipsoid at (max range of pattern) from sensor beam pattern
    double Range_sensor_max_range_operation; // max operation range of sensor
    // B2: exclusive software gates for range↔frame association / undelayed init
    // (sonar defaults: 0.4 < r < 6.0 associate; r > 0.5 may undelayed-init).
    double Range_assoc_min_m;
    double Range_assoc_max_m;
    double Range_init_min_m;
    // B4: when false, altitude never substitutes into FRAME.range for
    // undelayed_range init. Default true preserves sonar behavior.
    // Does not disable Altitude_update / vertical EKF.
    bool Range_allow_altitude_fallback;

    // Monocular camera parameters
    double Mono_cam_frame_period;  // 1/frame_rate  
    double Mono_cam_2_robot_axis_x;
    double Mono_cam_2_robot_axis_y;
    double Mono_cam_2_robot_axis_z;
    double Mono_cam_2_robot_pos_x;
    double Mono_cam_2_robot_pos_y;
    double Mono_cam_2_robot_pos_z;
    int Mono_cam_img_rows;
    int Mono_cam_img_cols;
    std::vector<double> Mono_cam_distortions;
    double Mono_cam_cc_u;
    double Mono_cam_cc_v;
    double Mono_cam_fc_u;
    double Mono_cam_fc_v;
    double Mono_cam_alpha_c;
    
    
    int Images_minimun_distance_new_points;
    int Images_half_patch_size_when_initialized;
    int Images_half_patch_size_when_matching;
    int Images_number_candidate_points_detected;
    int Images_max_innov_pixels;
    
    int Visual_delete_Maximun_number_feats_allowed;
    int Visual_delete_Maximun_number_anchors_allowed;
    int Visual_delete_minimun_feats_in_state_before_delete;    
    double Visual_delete_minimun_RatioMatched;
    
    
    
    bool Visual_update_use_1RANSAC_for_validation;
    double Visual_update_min_vel_for_update_feats;
    bool Visual_update_attitude_update;
    bool Visual_update_use_anchors;
    double Visual_update_uncertainty_depth_anchor_init;

    int Select_KeyFrames_min_n_frames_between_kf;
    int Select_KeyFrames_min_n_matches;
    double Select_KeyFrames_min_ratio_distance_depth;

    // position update from bundle adjustment (global slam)
    bool GS_xy_update;
    bool GS_z_update;
    double GS_xy_update_max_delta;
    double GS_z_update_max_delta;
    // position update from close loop (global slam)
    bool CL_xy_update;
    bool CL_z_update;
    double CL_xy_update_max_delta;
    double CL_z_update_max_delta;
    double CL_Sigma_x;
    double CL_Sigma_y;
    bool CL_Compute_Cp_from_start;
    double CL_min_vel_cl_uncertainty_update;

    bool Stats;

    // GSLAM-LC-TEST-A1 (disabled by default): one-shot coherent Local nav XY shift.
    bool Diagnostic_lc_a1_enabled{false};
    double Diagnostic_lc_a1_dx{4.0};
    double Diagnostic_lc_a1_dy{0.0};
    double Diagnostic_lc_a1_trigger_x{100.0};
    double Diagnostic_lc_a1_trigger_y{0.0};
    double Diagnostic_lc_a1_trigger_radius_m{8.0};
    double Diagnostic_lc_a1_min_travel_x_m{60.0};

} ;   





#endif /*PARAMETERS_H*/