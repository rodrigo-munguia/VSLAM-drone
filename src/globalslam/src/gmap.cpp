#include "gmap.hpp"
#include "gmap_ba_d5_log.hpp"
#include "gmap_relative_kf_init.hpp"
#include "gmap_visual_sync.hpp"
#include "gmap_map_mgmt_audit.hpp"
#include "gmap_landmark_identity.hpp"
#include "gmap_identity_runtime_audit.hpp"
#include "gmap_map_clone.hpp"
#include "gmap_vgraph_runtime_diag.hpp"


//-------------------------------------------
// Init Gmap
void GMAP::InitGmap()
{
    if (PAR.Adaptive_revisit_shadow_enabled) { adaptive_progress_.emplace(); }
    Gmap.idx_ref_pose_slam = 0;
    // Preserve next_landmark_id high-watermark across reset (obsolete snapshots).
    gmap_landmark_id::clear_landmark_storage(Gmap);
    Gmap.KeyFDATA.clear();
    Gmap.Vgraph.clear();

    cam_parameters.distortions = &PAR.Mono_cam_distortions[0];
    cam_parameters.cc[0] = PAR.Mono_cam_cc_u;
    cam_parameters.cc[1] = PAR.Mono_cam_cc_v;
    cam_parameters.fc[0] = PAR.Mono_cam_fc_u;
    cam_parameters.fc[1] = PAR.Mono_cam_fc_v;
    cam_parameters.alpha_c = PAR.Mono_cam_alpha_c;           
           
    total_init_anchors = 0;
    total_delete_anchors = 0;
    birth_gate_attempts = 0;
    birth_gate_accepted = 0;
    birth_gate_rejected = 0;
    have_prev_ekf_cam_pose_ = false;
    sync_admit_mode_ = gmap_visual_sync::AdmitMode::Open;
    sync_boundary_keyframe_id_ = 0;
    newly_admitted_keyframe_ids_.clear();

    // initialice store structure for log system statistics            
    store.n_init_anchors = 0;            
    store.n_delete_anchors = 0;            
    store.total_comp_time = 0;            
    store.n_anchors_per_step.first.clear();
    store.n_anchors_per_step.second.clear();
    store.time_per_step.first.clear(); 
    store.time_per_step.second.clear(); 
    store.n_kf_per_step.first.clear();
    store.n_kf_per_step.second.clear(); 

    cout << "gmap -> initialized" << endl; 
}


//------------------------------------------
// Add a Keyframe to the buffer
// Rodrigo M. 20222
void GMAP::Add_Kf(KEYFRAME &kf)
{

    Kf_buffer.push_back(kf);
    //cout << "Kf " << Kf_buffer.size() << " added" << endl;

}

//----------------------------------------
// Get Global Map
void GMAP::Get_GlobalMap(GLOBAL_MAP &Gmap_c)
{
   // Watermark: dst=Gmap_c (often authoritative) must not regress if older.
   gmap_identity_runtime_audit::log_snapshot_event("gmap_get_pre", Gmap, "src");
   gmap_identity_runtime_audit::log_snapshot_event("gmap_get_pre_dst", Gmap_c, "dst");
   gmap_landmark_id::assign_global_map_preserving_id_watermark(Gmap_c, Gmap);
   gmap_identity_runtime_audit::log_snapshot_event("gmap_get_post", Gmap_c, "dst");
   gmap_identity_runtime_audit::check_boundary("gmap_get_post", Gmap_c);
}
//------------------------------------------
// Set global map
// Rodrigo M. 20222
void GMAP::Set_GlobalMap(GLOBAL_MAP &Gmap_c)
{
  gmap_identity_runtime_audit::log_snapshot_event("gmap_set_pre_src", Gmap_c, "incoming");
  gmap_identity_runtime_audit::log_snapshot_event("gmap_set_pre_dst", Gmap, "authoritative");
  gmap_landmark_id::assign_global_map_preserving_id_watermark(Gmap, Gmap_c);
  gmap_identity_runtime_audit::log_snapshot_event("gmap_set_post", Gmap, "authoritative");
  gmap_identity_runtime_audit::check_boundary("gmap_set_post", Gmap);
}

void GMAP::Commit_consolidated_observations(GLOBAL_MAP & staged, int closing_slot)
{
  // Both matrices own their storage. Swapping them and the observation vectors
  // keeps this publication free of allocation and leaves all pose/identity data in place.
  Gmap.Vgraph.swap(staged.Vgraph);
  auto & current = Gmap.KeyFDATA[closing_slot];
  auto & proposed = staged.KeyFDATA[closing_slot];
  const auto previous_size = current.Matched_landmark_ids.size();
  current.Matched_landmark_ids.swap(proposed.Matched_landmark_ids);
  current.UV_Matched_points.swap(proposed.UV_Matched_points);
  for (std::size_t i = previous_size; i < current.Matched_landmark_ids.size(); ++i) {
    const auto slot = Gmap.id_to_index.find(current.Matched_landmark_ids[i])->second;
    Gmap.AnchorsDATA[slot].n_kf_matched = staged.AnchorsDATA[slot].n_kf_matched;
  }
}

void GMAP::Extract_detection_snapshot(GLOBAL_MAP & out) const
{
  // Deep clone: OpenCV Mats must not alias authoritative storage after unlock.
  out = gmap_map_clone::deep_clone(Gmap);
  gmap_identity_runtime_audit::log_snapshot_event(
    "gmap_extract_detection", out, "owned_detect");
  gmap_identity_runtime_audit::check_boundary("gmap_extract_detection", out);
}

//------------------------------------------
arma::vec::fixed<3>  GMAP::Get_delta_pos()
{
  return Delta_kf_n;      
}


//------------------------------------------
// Perform a full global map update step
// Rodrigo M. 20222
void GMAP::Update()
{
    Update({});
}

void GMAP::Update(const std::function<void(const KEYFRAME &)> & capture_original)
{
    static double total_comp_time = 0;
    static double step = 0;
    step++;
    gmap_vgraph_runtime_diag::begin_gmap_update();
    //------------------------------------------------------
    // After a close loop perform a full update of the visibility graph
    
    
    //-------------------------------------------------------
    // Grow the global map: Add new Keyframes and new Map Point
    auto ct_i = std::chrono::high_resolution_clock::now();  
    bool new_kf = false;
    double ba_ms_local = 0.0;
    // LC-CONSISTENCY-A3: drop incompatible KFs (suspend / pre-sync watermark).
    {
      std::vector<KEYFRAME> kept;
      kept.reserve(Kf_buffer.size());
      for (auto & kf : Kf_buffer) {
        if (!gmap_visual_sync::should_admit_keyframe(
              sync_admit_mode_, sync_boundary_keyframe_id_, kf.keyframe_id))
        {
          cout << "gmap-> STALE_KF_REJECTED id=" << kf.keyframe_id
               << " mode=" << static_cast<int>(sync_admit_mode_)
               << " watermark=" << sync_boundary_keyframe_id_ << endl;
          continue;
        }
        kept.push_back(std::move(kf));
      }
      Kf_buffer.swap(kept);
    }
    newly_admitted_keyframe_ids_.clear();
    for(int k = 0; k < Kf_buffer.size() ; k++ )
    {   
        // Add new keyframes to the global map
        Gmap.KeyFDATA.push_back(Kf_buffer[k]);
        new_kf = true; // if a new keyframe has been added set this flag
        KEYFRAME & kf_new = Gmap.KeyFDATA.back();
        const int idx_new = static_cast<int>(Gmap.KeyFDATA.size()) - 1;

        // Absolute EKF camera pose as admitted (before any relative rewrite).
        const gmap_relative_kf_init::CamPose T_ekf_curr =
          gmap_relative_kf_init::from_keyframe(kf_new);
        // M7.7.2: immutable Local pose provenance (never rewritten by init/BA).
        if (!kf_new.local_original_valid) {
          kf_new.t_c2n_local_original = kf_new.t_c2n;
          kf_new.local_original_valid = true;
        }
        gmap_ba_d5::dump_kf_pose("ekf_admit", idx_new, kf_new);
        if (capture_original) { capture_original(kf_new); }

        // BA-D6 / CONFIG-A1 / KF-Z-A5: hybrid XY-rel/Z-abs is production default.
        // Must run before match / triangulation so the pipeline uses T_GS.
        // Absolute admit: Init_relative_kf_pose_enable:=false / env=0.
        // Full-relative: Init_hybrid_kf_z_absolute_enable:=false / HYBRID env=0.
        const gmap_relative_kf_init::InitMode init_mode =
          gmap_relative_kf_init::select_init_mode(
            PAR.Init_relative_kf_pose_enable,
            PAR.Init_hybrid_kf_z_absolute_enable,
            have_prev_ekf_cam_pose_,
            idx_new);
        if (init_mode != gmap_relative_kf_init::InitMode::Absolute)
        {
          const gmap_relative_kf_init::CamPose T_gs_prev =
            gmap_relative_kf_init::from_keyframe(Gmap.KeyFDATA[idx_new - 1]);
          const gmap_relative_kf_init::CamPose T_full_rel =
            gmap_relative_kf_init::propagate(
              T_gs_prev, prev_ekf_cam_pose_, T_ekf_curr);
          gmap_relative_kf_init::CamPose T_gs_curr = T_full_rel;
          if (init_mode == gmap_relative_kf_init::InitMode::HybridXyRelZAbs) {
            T_gs_curr = gmap_relative_kf_init::propagate_xy_rel_z_abs(
              T_gs_prev, prev_ekf_cam_pose_, T_ekf_curr);
          }
          gmap_relative_kf_init::apply_cam_pose(kf_new, T_gs_curr);
          gmap_ba_d5::dump_kf_pose(
            init_mode == gmap_relative_kf_init::InitMode::HybridXyRelZAbs
              ? "hybrid_admit"
              : "rel_admit",
            idx_new, kf_new);
          gmap_relative_kf_init::maybe_log_admit_z(
            init_mode,
            idx_new,
            kf_new.keyframe_id,
            T_ekf_curr.t_c2n(2),
            T_full_rel.t_c2n(2),
            kf_new.t_c2n(2),
            T_gs_prev.t_c2n(2));
        } else {
          gmap_relative_kf_init::maybe_log_admit_z(
            init_mode,
            idx_new,
            kf_new.keyframe_id,
            T_ekf_curr.t_c2n(2),
            T_ekf_curr.t_c2n(2),
            kf_new.t_c2n(2),
            have_prev_ekf_cam_pose_ && idx_new > 0
              ? Gmap.KeyFDATA[idx_new - 1].t_c2n(2)
              : T_ekf_curr.t_c2n(2));
        }

        prev_ekf_cam_pose_ = T_ekf_curr;
        have_prev_ekf_cam_pose_ = true;
        // After first valid post-sync admit, watermark is consumed — ordinary
        // relative init resumes with this T_ekf as the new prev.
        if (sync_admit_mode_ == gmap_visual_sync::AdmitMode::Bound &&
          kf_new.keyframe_id > sync_boundary_keyframe_id_)
        {
          cout << "gmap-> FIRST_POST_SYNC_KF id=" << kf_new.keyframe_id
               << " cleared_bound=" << sync_boundary_keyframe_id_ << endl;
          sync_admit_mode_ = gmap_visual_sync::AdmitMode::Open;
          sync_boundary_keyframe_id_ = 0;
        }
        //cout << Kf_buffer[k].frame << endl;

        if (gmap_map_mgmt_audit::enabled()) {
          gmap_map_mgmt_audit::begin_kf(
            idx_new, kf_new, static_cast<int>(Gmap.AnchorsDATA.size()),
            PAR.BA_max_n_previous_kf_for_search_matches,
            PAR.Init_min_distance_to_previous_mapped_features);
        }
        
            //------------- Try to match the global map points in the new kf  
            Match_Gmap_points_into_new_KF();
            
            //------------- Update the visibility graph for taking into account the new keyframe
            
            Update_Visibility_Graph_with_new_KF();
           
         
        if (Gmap.KeyFDATA.size() > 1)        
        { 
            //------------- Initialize new global map points
            std::vector<int64> idx_new_points = Init_new_map_points();
            //cout << idx_new_points.size() << endl;
            //cout << Gmap.Vgraph << endl;
            
            if (idx_new_points.size() > 0) // if new map points have been initialized
            {          
                std::vector<int> idx_kf_m; 
                std::vector<int64> idx_pt_m; 
                //-------------- Try to match the new map points in previous KF
                Match_New_points_into_previous_KF(idx_new_points, idx_kf_m, idx_pt_m );                

                //-------------- Update the visibility graph for taking into account the new map points
                //cout << " Before: " << endl;
                //cout << Gmap.Vgraph << endl;
                Update_Visibility_Graph_with_matches_of_new_points(idx_new_points,idx_kf_m, idx_pt_m );
                // cout << " After: " << endl;
                //cout << Gmap.Vgraph << endl;
                //( solve first row/column of zeros)

                //cout << Gmap.Vgraph << endl;       
            }
        }

        // Flush early KFs in a multi-KF buffer immediately; keep the last tick
        // open so Delete/BA stats can attach to the final admitted KF.
        if (gmap_map_mgmt_audit::enabled() && k + 1 < static_cast<int>(Kf_buffer.size())) {
          gmap_map_mgmt_audit::flush_kf(Gmap, 0.0);
        }

        // M7.7.2: eligibility only after coherent admit (match + Vgraph for this KF).
        newly_admitted_keyframe_ids_.push_back(kf_new.keyframe_id);
        
    }
    const int n_kf_drained = static_cast<int>(Kf_buffer.size());
    Kf_buffer.clear();
    //--------------------------------------------------------

   if ((new_kf == true)&&(Gmap.KeyFDATA.size()>2))
        {
           // Delete map points that have not been matched in a minimun number of keyframes
           std::vector<std::vector<int>> kf_vg_info; 
           Delete_points(kf_vg_info);
           gmap_identity_runtime_audit::check_boundary("after_delete", Gmap);
           
           // Update visibility graph           
           Update_Visibility_Graph_with_deleted_points(kf_vg_info);
           gmap_vgraph_runtime_diag::write_snapshot("after_delete", Gmap);
           
           //cout << Gmap.Vgraph << endl;
           
           // G6d: incremental BA is independently gated (feedback is separate).
           if (PAR.Enable_global_ba) {
             const auto ba_t0 = std::chrono::high_resolution_clock::now();
             Bundle_adjustment();
             const auto ba_t1 = std::chrono::high_resolution_clock::now();
             ba_ms_local =
               std::chrono::duration<double, std::milli>(ba_t1 - ba_t0).count();
             gmap_identity_runtime_audit::check_boundary("after_ba", Gmap);
             gmap_vgraph_runtime_diag::write_snapshot("after_ba", Gmap);
           } else {
             Delta_kf_n.zeros();
           } 

           // Update matches and visibility graph  
           /*
           cout << endl;
           for (int i = 0; i < Gmap.Vgraph.n_rows ; i++ )
            {
                for (int j = 0; j < Gmap.Vgraph.n_rows ; j++ )
                    {
                        cout << (int)Gmap.Vgraph.at(i,j) << " ";
                    }
                    cout << endl;    
                }
           */     
           int q = 10;
        }

     auto ct_f = std::chrono::high_resolution_clock::now();
     auto elapsed = std::chrono::duration_cast<std::chrono::nanoseconds>(ct_f - ct_i);
     double comp_time_per_step = elapsed.count() * 1e-9;   
     total_comp_time = total_comp_time + comp_time_per_step;
     if (gmap_vgraph_runtime_diag::enabled()) {
       std::size_t n_obs = 0;
       for (const auto & kf : Gmap.KeyFDATA) {
         n_obs += kf.Matched_landmark_ids.size();
       }
       gmap_vgraph_runtime_diag::log_gmap_update_overhead(
         comp_time_per_step * 1e3, ba_ms_local, n_kf_drained,
         static_cast<int>(Gmap.KeyFDATA.size()),
         static_cast<int>(Gmap.AnchorsDATA.size()),
         static_cast<int>(n_obs));
       gmap_vgraph_runtime_diag::flush_insert_counters("gmap_update");
       if (new_kf) {
         gmap_vgraph_runtime_diag::write_snapshot("ordinary_update", Gmap);
       }
     }
     if (gmap_map_mgmt_audit::enabled() && new_kf) {
       const double per_kf =
         n_kf_drained > 0 ? comp_time_per_step / static_cast<double>(n_kf_drained)
                          : comp_time_per_step;
       gmap_map_mgmt_audit::flush_kf(Gmap, per_kf);
     }

     // store statitics 
     if(PAR.Stats){
                //cout << "GSLAM step:" << step << endl;
                store.n_kf = Gmap.KeyFDATA.size();
                store.n_init_anchors = total_init_anchors;
                store.n_delete_anchors = total_delete_anchors;
                store.total_comp_time = total_comp_time;
                store.time_per_step.first.push_back(step);
                store.time_per_step.second.push_back(comp_time_per_step);
                store.n_anchors_per_step.first.push_back(step);
                store.n_anchors_per_step.second.push_back(total_init_anchors-total_delete_anchors);
                store.n_kf_per_step.first.push_back(step);
                store.n_kf_per_step.second.push_back(Gmap.KeyFDATA.size());                
                
      }   

}

void GMAP::Sync_admit_suspend()
{
  sync_admit_mode_ = gmap_visual_sync::AdmitMode::Suspend;
  sync_boundary_keyframe_id_ = 0;
  cout << "gmap-> SYNC_ADMIT_SUSPEND" << endl;
}

void GMAP::Sync_admit_open()
{
  sync_admit_mode_ = gmap_visual_sync::AdmitMode::Open;
  sync_boundary_keyframe_id_ = 0;
  cout << "gmap-> SYNC_ADMIT_OPEN (no rebase)" << endl;
}

void GMAP::Sync_on_local_applied(
  double dx, double dy, uint64_t last_generated_kf_id)
{
  if (have_prev_ekf_cam_pose_) {
    gmap_visual_sync::rebase_cam_pose_xy(prev_ekf_cam_pose_, dx, dy);
  }
  sync_admit_mode_ = gmap_visual_sync::AdmitMode::Bound;
  sync_boundary_keyframe_id_ = last_generated_kf_id;
  cout << "gmap-> REFERENCE_REBASED dx=" << dx << " dy=" << dy
       << " watermark=" << last_generated_kf_id
       << " had_prev=" << (have_prev_ekf_cam_pose_ ? 1 : 0) << endl;
}