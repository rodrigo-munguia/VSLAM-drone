#ifndef EKF_H
#define EKF_H

//#include </usr/include/armadillo>
#include <armadillo>
#include <cstdint>
#include <string>
#include "parameters.hpp"
#include "attitude_representation.hpp"
#include "localslam_types.hpp"
#include "ekf_types.hpp"
#include "ekf_visual_shared_orb.hpp"
#include <opencv2/opencv.hpp>
#include "../../common/keyframe_types.hpp"
#include "../../common/Vision/vision.hpp"



using namespace arma;

class EKF
{

    public:        
                
                   
        
        EKF(parameters &par) // constructor
        {
            PAR = par;             
            initialized = false;  

            // initialice store structure for log system statistics 
            store.n_init_feats = 0;
            store.n_init_anchors = 0;
            store.n_delete_feats = 0;
            store.n_delete_anchors = 0;
            store.total_exec_time = 0;
            store.total_comp_time = 0;
            store.n_feats_per_frame.first.clear();
            store.n_feats_per_frame.second.clear();
            store.n_anchors_per_frame.first.clear();
            store.n_anchors_per_frame.second.clear();
            store.time_per_frame.first.clear(); 
            store.time_per_frame.second.clear();
            shared_orb_mode_ = localslam::shared_orb_mode_from_env();
        }
        
         

    private:

        arma::vec x;  // State vector
        arma::mat P;  // Covariance Matrix 
        
        arma::mat::fixed<2,2> Pc; // Covariance Matrix for loop closure
        double Cl_radius_uncertainty;
        bool Compute_Pc_flag;
        

        std::vector<FEAT> FeatsDATA;
        std::vector<FEAT> AnchorsDATA;

        CAM cam_parameters;
        arma::vec::fixed<3> t_c2r;  // vector defining the position of the camara respect to the robot frame 
        arma::mat::fixed<3,3> Rr2c; // Robot to camera rotation matrix

        KEYFRAME KF_selected; // for storing selected keyframes        
        KEYFRAME KF_cl; // for the closing loop process        
        bool NewKF_available;
        bool New_KF_cl;

        bool NewRobotState_available;        

        bool initialized; 
        parameters PAR;
        /** Locked at first successful system_init*; representation cannot change mid-session. */
        localslam::AttitudeRepresentationSession attitude_session_;
        /**
         * LEGACY QUARANTINE (LSLAM-QUAT-A1/A2): inactive quaternion process model.
         * Wrong velocity frame (nav-style p+=vΔt), Jac-after-propagate. Do not dispatch
         * from Attitude_representation=quaternion. Future quaternion mode uses
         * prediction_quat_nav_to_body_noise_driven (LSLAM-QUAT-A3), not this function.
         */
        void prediction_quat_noise_driven(double delta_t);
        /**
         * LSLAM-QUAT-A3 verified nav→body quaternion predictor (direct-state).
         * Not dispatched from propagate_physical_interval while
         * kQuaternionEstimationReady is false. For tests / future integration only.
         * Returns false if the prior quaternion is invalid.
         */
        bool prediction_quat_nav_to_body_noise_driven(double delta_t);
        /** Needs timing-architecture update (not on timestamp-driven cycle). */
        void prediction_euler_differential_robot(ODOD &odod);
        /** Needs timing-architecture update (not on timestamp-driven cycle). */
        void prediction_euler_odometry_vw_robot(ODOV &odov);
        void prediction_euler_noise_driven(double delta_t);
        void prediction_compute_CL_cov(double delta_t);
        /**
         * LEGACY QUARANTINE: unused quaternion state init. Not wired to production
         * Attitude_representation. Do not revive without verified DCM↔quat fixtures.
         */
        void init_quat_system_state(DATA &dat);
        void init_euler_system_statet(DATA &dat);
        /**
         * LEGACY QUARANTINE: inactive 4-vector attitude update (no hemisphere
         * innovation; defective R). Do not dispatch from quaternion mode.
         */
        void Attitude_quat_Update(ATT &att);
        /**
         * LSLAM-QUAT-A4: nav→body relative 3-obs attitude update + post-correction
         * normalize. Not wired to production dispatch (gate closed). Returns false
         * on invalid measurement / numerical failure without mutating state.
         */
        bool Attitude_quat_nav_to_body_Update(ATT &att);
        /**
         * LSLAM-QUAT-A7a: A4 attitude update from an already converted nav→body
         * quaternion (quat-native ingress). Preserves A4 observation / Jac / R.
         * Not wired to production dispatch.
         */
        bool Attitude_quat_nav_to_body_Update_from_quat(
          const arma::vec::fixed<4> & q_meas_n2b);
        void Attitude_euler_Update(ATT &att);
        /** Apply shared quat normalize to (x,P) if quaternion corrections active. */
        bool apply_post_correction_quaternion_normalization();
        bool quaternion_corrections_active() const;
        void Speed_Update2(SPD &spd);
        void Speed_Update_nav_euler(SPD &spd);
        /** Returns true if altitude home was newly latched on this call. */
        bool Altitude_update(ALT &alt);
        void Rangetobase_update(RANGETOBASE &rangetobase);
        void Visual_update_e(FRAME *frame);
        void Visual_update_e_init_feat_wr(FRAME *frame);
        void Visual_update_e_init_feat_delayed(FRAME *frame);
        void Visual_update_e_init_anchors();
        void Get_img_points_for_init_feats(FRAME *frame, vector<cv::KeyPoint>& Points, cv::Mat &Descriptors, vector<cv::Mat> &Patches_init, vector<cv::Mat> &Patches_match);
        arma::vec::fixed<3> Triangulate_sigle_3d_point(cv::Point2f &uv1d,cv::Point2f &uv2d,arma::mat::fixed<3,3> &Rn2c_1,arma::vec::fixed<3> &t_c2n_1,arma::mat::fixed<3,3> &Rn2c_2,arma::vec::fixed<3> &t_c2n_2 );

        
        void Remove_close_points(vector<cv::KeyPoint>& output_KP, vector<cv::KeyPoint>&  input_KP);
        void Delete_i_feat_(int idx);
        int Visual_match_feats(FRAME *frame);
        int Visual_match_feats_by_descriptors_e(FRAME *frame);
        void Visual_match_SelectKeyFrames(FRAME *frame, int n_m_points,arma::vec::fixed<3> t_c2r, arma::mat::fixed<3,3> Rr2c, arma::vec::fixed<3> r_N, arma::mat::fixed<3,3> Rn2r);        
        void Visual_delete_feats();
        void Visual_update_WO_val();
        void Visual_update_With_val_e();
        void Visual_update_anchors_WO_val_e();
        void Visual_update_feats_WO_val_e();
        void Visual_update_One_Point_ransac_hypotheses_e(std::vector<int> &z_li_f,std::vector<int> &z_li_a);
        void Visual_update_One_Point_ransac_e(std::vector<int> &z_lx_f,std::vector<int> &z_lx_a);
        void Visual_update_One_Point_ransac_rescue_hi_inliers_e(std::vector<int> &z_li_f,std::vector<int> &z_li_a,std::vector<int> &z_hi_f,std::vector<int> &z_hi_a );
        
        void Store_info(double time);

        double yaw_at_home{0.0};
        /** Architecture C1: absolute AHRS Euler measurements (Modes 1/2). */
        bool use_c1_attitude_measurements_{false};

        /** Instance-owned altitude home (replaces process-static latch). */
        bool alt_home_ready_{false};
        double alt_at_home_{0.0};
        long int alt_home_time_ms_{0};
        bool alt_home_latched_event_{false};

        /** A3/A4 — Mode 2 external XY origin / temporary aiding / cutoff. */
        bool external_xy_aiding_active_{false};
        bool external_xy_origin_ready_{false};
        bool external_xy_origin_pending_{true};
        bool external_xy_used_delayed_origin_{false};
        bool external_xy_handover_completed_{false};
        /** Acquisition-time EKF initialization epoch (all modes); set at init latch. */
        int64_t initialization_epoch_t0_ns_{-1};
        int64_t external_xy_t0_ns_{-1};
        int64_t external_xy_t_cut_ns_{-1};  // <0 = no cut yet
        int64_t external_xy_last_fused_ns_{-1};
        uint64_t external_xy_fused_count_{0};
        uint64_t external_xy_rejected_post_cut_{0};
        std::string external_xy_handover_reason_;
        double external_xy_ref_n_x_{0.0};
        double external_xy_ref_n_y_{0.0};
        double external_xy_ref_l_x_{0.0};
        double external_xy_ref_l_y_{0.0};

    public:
        
        STORE store;
        
        void system_init(DATA &dat);
        /**
         * Mode 1 / C1: initialize Euler states from historical orientation.
         * dat provides the init epoch timestamps; φ,θ,ψ override Robot_init_*.
         */
        void system_init_c1_orientation(
          DATA & dat, double phi0, double theta0, double psi0,
          double east_mps = 0.0, double north_mps = 0.0);
        /**
         * LSLAM-QUAT-A7a Mode 0 (legacy instant) quaternion init.
         * Same policies as init_euler_system_statet: Robot_init_* attitude /
         * position, yaw_at_home from dat.att.yaw, ω=v=0. Does not revive
         * legacy init_quat_system_state. Test / A7b-only; gate closed.
         * Returns false without mutating if quaternion / cov construction fails.
         */
        bool system_init_quat_mode0(DATA & dat);
        /**
         * LSLAM-QUAT-A7a Mode 1/2 C1 quaternion init from absolute attitude and
         * navigation-frame horizontal velocity (ENU-like east/north).
         * yaw_at_home=0, C1 absolute measurements. ω seeded 0 (LS policy).
         * v_body = R(q) * v_nav. Mode 2 XY aiding remains caller-driven.
         */
        bool system_init_quat_c1(
          DATA & dat, const arma::vec::fixed<4> & q_n2b,
          double east_mps = 0.0, double north_mps = 0.0);
        void ekf_step(DATA &dat);       
        bool get_ekf_initialized_state();
        void set_ekf_initialized_statet(bool state);
        double get_yaw_at_home() const { return yaw_at_home; }
        bool uses_c1_attitude_measurements() const
        {
          return use_c1_attitude_measurements_;
        }
        void clear_c1_attitude_convention()
        {
          use_c1_attitude_measurements_ = false;
        }
        /**
         * A3 — Horizontal position update in internal nav frame.
         * z observes x(7), x(8); R = σ_xy² I_2. Returns false if rejected.
         */
        bool Position_xy_update(const POS_XY & z_xy);
        /**
         * A3/A4 — Ingest normalized external XY (N-frame) at acquisition time.
         * Rejects meas_ns >= t_cut without fusing or committing (caller uses
         * aiding_active for state-time commit gating).
         */
        bool External_xy_n_observe(double x_n, double y_n, int64_t meas_ns = 0);
        void set_external_xy_aiding_active(bool active);
        bool external_xy_aiding_active() const { return external_xy_aiding_active_; }
        void clear_external_xy_origin();
        bool set_external_xy_origin_at_t0(double ref_n_x, double ref_n_y);
        bool external_xy_origin_ready() const { return external_xy_origin_ready_; }
        bool external_xy_origin_pending() const { return external_xy_origin_pending_; }
        bool external_xy_used_delayed_origin() const
        {
          return external_xy_used_delayed_origin_;
        }
        /** A4: start aided preparation; t_cut_ns < 0 means wait for command. */
        void begin_external_xy_aiding(int64_t t0_ns, int64_t t_cut_ns);
        /**
         * Latch acquisition-time cutoff (never extends an earlier cut).
         * Returns true if a new/earlier cut was accepted.
         */
        bool latch_external_xy_cutoff(int64_t t_cut_ns, const std::string & reason);
        /** Complete handover if state/acq time reached cut; returns true if newly completed. */
        bool maybe_complete_external_xy_handover(int64_t time_ns, const char * reason);
        bool external_xy_handover_completed() const
        {
          return external_xy_handover_completed_;
        }
        int64_t initialization_epoch_t0_ns() const
        {
          return initialization_epoch_t0_ns_;
        }
        int64_t external_xy_t0_ns() const { return external_xy_t0_ns_; }
        int64_t external_xy_t_cut_ns() const { return external_xy_t_cut_ns_; }
        int64_t external_xy_last_fused_ns() const { return external_xy_last_fused_ns_; }
        uint64_t external_xy_fused_count() const { return external_xy_fused_count_; }
        uint64_t external_xy_rejected_post_cut() const
        {
          return external_xy_rejected_post_cut_;
        }
        const std::string & external_xy_handover_reason() const
        {
          return external_xy_handover_reason_;
        }
        /**
         * Seed P(7,7)/P(8,8) for deterministic XY-update tests (init uses ~ε).
         * Does not clear cross-covariances.
         */
        void seed_position_xy_variance(double variance);
        bool altitude_home_ready() const { return alt_home_ready_; }
        double altitude_home_internal() const { return alt_at_home_; }
        long int altitude_home_time_ms() const { return alt_home_time_ms_; }
        /** True once after a new altitude-home latch; clears the event. */
        bool consume_altitude_home_latched_event();
        void reset_altitude_home(); 
        LOCALSLAM_DATA get_lslam_data();
        bool get_KeyFrame(KEYFRAME &KF);
        bool get_KeyFrameCL(KEYFRAME &KF);
        bool keyframe_pending() const { return NewKF_available; }
        bool keyframe_cl_pending() const { return New_KF_cl; }
        /** True after Visual_update_e ran; not consumed. */
        TimestampNs visual_image_stamp() const { return visual_image_stamp_; }
        bool visual_update_executed() const { return visual_update_executed_; }
        /** True once after a visual update this cycle; then clears. */
        bool consume_visual_update_executed();
        bool get_RobotState(arma::vec::fixed<13> &x_r,double &radius_uncertainty);
        /** Consistent robot-state + 13x13 P snapshot (clears NewRobotState_available). */
        bool get_RobotStateSnapshot(
          arma::vec::fixed<13> & x_r,
          arma::mat::fixed<13, 13> & P_r,
          double & radius_uncertainty);
        /**
         * Read-only copy of robot state and 13×13 covariance (does not clear
         * NewRobotState_available). Used by regression tests / diagnostics.
         */
        void copy_robot_state_and_cov(
          arma::vec::fixed<13> & x_r,
          arma::mat::fixed<13, 13> & P_r) const;
        /**
         * Apply Global SLAM translation delta (internal nav). Returns the
         * actual applied components after GS_/CL_ axis gates. Does not modify P.
         * close_loop resets Pc only when at least one axis is applied.
         */
        struct PosDeltaApplyResult
        {
          bool applied{false};
          double applied_dx{0.0};
          double applied_dy{0.0};
          double applied_dz{0.0};
          bool reset_pc{false};
        };
        PosDeltaApplyResult Update_pos_with_delta(
          arma::vec::fixed<3> delta_pos, string type);
        struct CoherentNavShiftResult
        {
          bool applied{false};
          double dx{0.0};
          double dy{0.0};
          double cam_x_before{0.0};
          double cam_y_before{0.0};
        };
        /** TEST-A1: shift nav camera + landmarks; does not touch P or Pc. */
        CoherentNavShiftResult apply_diagnostic_coherent_nav_xy_shift(double dx, double dy);
        bool maybe_apply_lc_test_a1(bool & fired_once);
        void SetCompute_Pc_flag(bool state);
        void set_ekf_visual_update(bool state);

        /** A8: apply intrinsics into PAR + cam_parameters (pointer into PAR.distortions). */
        void set_camera_intrinsics(
          int img_cols,
          int img_rows,
          double fc_u,
          double fc_v,
          double cc_u,
          double cc_v,
          double alpha_c,
          const std::vector<double> & distortions);

        /**
         * G3: identity used when selecting keyframes. Call on session create and
         * whenever epoch_id bumps after successful system_init. Resets the
         * per-epoch keyframe_id counter.
         */
        void set_reference_identity(
          const slam_identity::UuidBytes & session_id, uint64_t epoch_id);

        slam_identity::UuidBytes reference_session_id() const { return ref_session_id_; }
        uint64_t reference_epoch_id() const { return ref_epoch_id_; }

        /** Highest assigned keyframe_id this epoch (0 if none). LC-CONSISTENCY-A3. */
        uint64_t last_generated_keyframe_id() const
        {
          return next_keyframe_id_ > 1 ? (next_keyframe_id_ - 1) : 0;
        }

        /**
         * True after init on the timestamp-driven (noise_driven) path.
         * t_state is the physical instant of (x, P); not wall/compute time.
         */
        bool state_time_authoritative() const { return state_time_authoritative_; }
        TimestampNs state_time() const { return state_time_; }
        TimestampNs last_consumed_measurement_time() const
        {
          return last_consumed_meas_time_;
        }
        /** Diagnostic-only: record acquisition time of a consumed measurement. */
        void note_consumed_measurement_time(const DATA & dat);
        void clear_temporal_state();

        bool uses_timestamp_driven_prediction() const;
        /** Initialized noise_driven estimator with a latched t_state. */
        bool measurement_time_path_active() const;
        /**
         * Re-establish authoritative state time after temporal clear (e.g.
         * set_reference_identity on epoch bump right after system_init).
         */
        void latch_authoritative_state_time_after_init(const DATA & dat);

        struct PhysicalPropagateReport
        {
          bool success{false};
          double requested_s{0.0};
          double integrated_s{0.0};
          int substeps{0};
          double max_substep_s{0.0};
          double unaccounted_s{0.0};
        };

        struct NominalPhysicalPredictResult
        {
          bool executed{false};
          bool skipped_not_initialized{false};
          bool skipped_invalid_clock{false};
          bool skipped_backward_clock{false};
          bool skipped_not_due{false};
          bool skipped_gap_too_large{false};
          bool skipped_propagation_failed{false};
          double applied_dt_s{0.0};
          PhysicalPropagateReport propagate{};
        };

        /** True when logical − t_state ≥ 1/Max_freq_output. */
        bool regular_cycle_is_due(const TimestampNs & logical_time) const;
        /** Propagate (x,P,t_state) to target; gap checked on the original Δt. */
        NominalPhysicalPredictResult propagate_authoritative_state_to_time(
          const TimestampNs & target_time);
        /** Due-gated prediction to logical cap (tests / helpers). */
        NominalPhysicalPredictResult run_cycle_physical_prediction(
          const TimestampNs & logical_cap);
        bool new_robot_state_pending() const { return NewRobotState_available; }

        /** Gate A / regression: bounded substep noise-driven propagation. */
        PhysicalPropagateReport propagate_physical_interval_for_test(double dt_total);
        void test_assign_robot_state(
          const arma::vec::fixed<13> & x_r,
          const arma::mat::fixed<13, 13> & P_r);
        /** Assign full augmented state/covariance (robot + XYZ landmarks). */
        void test_assign_full_state(const arma::vec & x_full, const arma::mat & P_full);
        void test_copy_full_state(arma::vec & x_full, arma::mat & P_full) const;
        void test_invoke_noise_driven_prediction(double delta_t);
        /** LSLAM-QUAT-A3 test hook — does not enable operational quaternion mode. */
        bool test_invoke_quat_nav_to_body_prediction(double delta_t);
        /**
         * LSLAM-QUAT-A4 test: lock session as Quaternion for correction/normalize
         * hooks without opening kQuaternionEstimationReady / production dispatch.
         */
        void test_enable_quaternion_correction_hooks();
        bool test_invoke_quat_nav_to_body_attitude_update(ATT & att);
        bool test_invoke_quat_nav_to_body_attitude_update_from_quat(
          const arma::vec::fixed<4> & q_meas_n2b);
        bool test_system_init_quat_mode0(DATA & dat);
        bool test_system_init_quat_c1(
          DATA & dat, const arma::vec::fixed<4> & q_n2b,
          double east_mps = 0.0, double north_mps = 0.0);
        /** LSLAM-QUAT-A4 test hook for aux normalize (Altitude_update is private). */
        bool test_invoke_altitude_update(ALT & alt);
        /** LSLAM-QUAT-A7b: expose session lock status for production dispatch tests. */
        bool test_quaternion_corrections_active() const;
        void test_invoke_speed_update_nav_euler(SPD & spd);
        void test_invoke_rangetobase_update(RANGETOBASE & rangetobase);
        /**
         * LSLAM-QUAT-A5 test: seed one matched XYZ feature at landmark state indices
         * [13,15] (requires x.n_elem >= 16) with predicted/matched image points.
         */
        void test_seed_matched_xyz_feature(
          const arma::vec::fixed<3> & landmark_xyz,
          const cv::Point2f & predicted_uv,
          const cv::Point2f & matched_uv);
        void test_clear_visual_features();
        void test_invoke_visual_feats_wo_val();
        /** LSLAM-QUAT-A7b: exercise 1-Point RANSAC visual path under quat session. */
        void test_invoke_visual_with_val();
        void test_set_visual_attitude_update(bool enabled);
        void test_set_camera_extrinsics(
          const arma::mat::fixed<3, 3> & Rr2c_in,
          const arma::vec::fixed<3> & t_c2r_in,
          const CAM & cam_in);
        /**
         * LSLAM-QUAT-A6 test: augment one XYZ landmark via production horizontal
         * init Jacobians + covariance blocks (no image feature detection).
         * Returns false if geometry/Jac invalid; leaves state unchanged on failure.
         */
        bool test_augment_horizontal_landmark(
          const cv::Point2d & uvd, double range_eff, double sig_depth);
        /** Test helper: latch a keyframe snapshot as if SelectKeyFrames ran. */
        void test_arm_pending_keyframe(const KEYFRAME & kf);
        /**
         * LSLAM-PERF-I3a test: fail propagate_physical_interval once the reported
         * substep count reaches n (n=0 → fail before first substep). -1 disables.
         */
        void test_set_fail_prediction_after_substeps(int n)
        {
          test_fail_prediction_after_substeps_ = n;
        }
        /** LSLAM-PERF-I4c: force shared-ORB mode in tests (default from env). */
        void test_set_shared_orb_mode(localslam::SharedOrbMode mode)
        {
          shared_orb_mode_ = mode;
        }
        localslam::SharedOrbMode test_shared_orb_mode() const
        {
          return shared_orb_mode_;
        }
        const localslam::FrameOrbPool & test_frame_orb_pool() const
        {
          return frame_orb_pool_;
        }
        void test_begin_visual_frame_orb_pool(FRAME * frame)
        {
          begin_visual_frame_orb_pool(frame);
        }
        void test_ensure_shared_orb_pool(FRAME * frame, bool charge_to_init = true)
        {
          ensure_shared_orb_pool(frame, charge_to_init);
        }
        void test_select_init_from_shared_pool(
          FRAME * frame,
          std::vector<cv::KeyPoint> & Points,
          cv::Mat & Descriptors)
        {
          select_init_from_shared_pool(frame, Points, Descriptors);
        }

private:
        int test_fail_prediction_after_substeps_{-1};
        localslam::SharedOrbMode shared_orb_mode_{localslam::SharedOrbMode::Orb1000};
        localslam::FrameOrbPool frame_orb_pool_{};
        uint64_t visual_frame_seq_{0};
        void begin_visual_frame_orb_pool(FRAME * frame);
        void ensure_shared_orb_pool(FRAME * frame, bool charge_to_init);
        void select_init_from_shared_pool(
          FRAME * frame,
          std::vector<cv::KeyPoint> & Points,
          cv::Mat & Descriptors);
        slam_identity::UuidBytes ref_session_id_{slam_identity::nil_uuid()};
        uint64_t ref_epoch_id_{0};
        uint64_t next_keyframe_id_{1};

        TimestampNs state_time_{};
        bool state_time_authoritative_{false};
        TimestampNs last_consumed_meas_time_{};
        bool visual_update_executed_{false};
        TimestampNs visual_image_stamp_{};

        struct MeasStepContext
        {
          bool rejected{false};
          bool equal_timestamp{false};
          bool did_propagate{false};
          TimestampNs meas_time{};
          PhysicalPropagateReport propagate{};
          const char * reject_reason{nullptr};
        };

        MeasStepContext run_measurement_time_prediction(DATA & dat);
        PhysicalPropagateReport propagate_physical_interval(double dt_total);
        bool datatype_commits_state_time(const std::string & data_type) const;
        void commit_authoritative_state_time(const TimestampNs & t);

        void stamp_keyframe_identity(KEYFRAME & kf, FRAME * frame, uint8_t stream);
};


#endif