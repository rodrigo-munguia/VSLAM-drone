#include "ekf.hpp"
#include "ekf_Jacobians.hpp"
#include "ekf_quat_visual.hpp"
#include "ekf_visual_hyp_block.hpp"
#include "ekf_visual_batch_block.hpp"
#include "visual_profile.hpp"
#include "../../common/Vision/vision.hpp"
#include "../../common/Transforms/Euler_to_Ra2b.hpp"



void EKF::Visual_update_With_val_e()
{
    double v = sqrt(x(10)*x(10) + x(11)*x(11)); // current velocity over the x-y plane    

    if (v > PAR.Visual_update_min_vel_for_update_feats) 
     {   
        const bool prof = localslam::visual_profile::enabled();
        // 1-Point RANSAC hypothesis and selection of low-innovation inliers
        std::vector<int> z_li_f;
        std::vector<int> z_li_a;
        Visual_update_One_Point_ransac_hypotheses_e(z_li_f,z_li_a);
        
        // Partial update using low-innovation inliers
        auto t0 = prof ? std::chrono::steady_clock::now()
                       : std::chrono::steady_clock::time_point{};
        Visual_update_One_Point_ransac_e(z_li_f,z_li_a);
        if (prof) {
          localslam::visual_profile::note_li_batch(
            localslam::visual_profile::ms_since(t0),
            static_cast<int>(z_li_f.size() + z_li_a.size()));
        }

        // "Rescue" high-innovation inliers
        std::vector<int> z_hi_f;
        std::vector<int> z_hi_a;
        t0 = prof ? std::chrono::steady_clock::now()
                  : std::chrono::steady_clock::time_point{};
        Visual_update_One_Point_ransac_rescue_hi_inliers_e(z_li_f,z_li_a,z_hi_f,z_hi_a );
        if (prof) {
          localslam::visual_profile::note_rescue(localslam::visual_profile::ms_since(t0));
        }

        // Partial update using high-innovation inliers
        t0 = prof ? std::chrono::steady_clock::now()
                  : std::chrono::steady_clock::time_point{};
        Visual_update_One_Point_ransac_e(z_hi_f,z_hi_a);
        if (prof) {
          localslam::visual_profile::note_hi_batch(
            localslam::visual_profile::ms_since(t0),
            static_cast<int>(z_hi_f.size() + z_hi_a.size()));
        }
   }


}


//--------------------
// get a random number in a range
// Rodrigo M. 2022
int random(int min, int max) //range : [min, max]
{
   static bool first = true;
   if (first) 
   {  
      std::srand( time(NULL) ); //seeding for the first time only!
      first = false;
   }
   return min + std::rand() % (( max + 1 ) - min);
}
//---------------------------------------------------------------------------------
// This function returns the index of a random matched feature or anchor,
// returns "type" = 0 if feature, "type = 1" if anchor
// Rodrigo M. 2022
int select_random_match(std::vector<FEAT> &FeatsDATA, std::vector<FEAT> &AnchorsDATA, int &type)
{
    std::vector<int> matched_index;
    
    for (int i = 0; i < FeatsDATA.size(); i++)
    {
        if(FeatsDATA[i].matched == true)
        {
          matched_index.push_back(i);  
        }
    }
    int max_idx_feats = matched_index.size()- 1; // store the size vector "matched_index" corresponding to features index
    for (int i = 0; i < AnchorsDATA.size(); i++)
    {
        if(AnchorsDATA[i].matched == true)
        {
          matched_index.push_back(i);  
        }
    }

    int rnd_idx = random(0,matched_index.size()-1);

    if(rnd_idx > max_idx_feats)
    {
        type = 1; // it is an anchor
    }
    else
    {
        type = 0; // it is a feature
    }
    return matched_index[rnd_idx];
}
//--------------------------------------------------------------------------------
// This function returns the Jacobian "Hi", measurement vector "zi", prediction vector "hi" and measurement noise matrix "Ri" for a single feat/anchor
// Rodrigo M. 2022
void FeatPrediction(arma::vec &x, std::vector<FEAT> &FeatsDATA, std::vector<FEAT> &AnchorsDATA, int type, int idx, CAM &camera_parameters, parameters &par, arma::mat &Rr2c,arma::vec::fixed<3> &t_c2r, arma::vec::fixed<2> &hi, arma::vec::fixed<2> &zi, arma::mat::fixed<2,2> &Ri, arma::mat &Hi, bool use_quaternion );

// Preserve pre-A5 linkage for isolated FeatPrediction tests (Euler default).
void FeatPrediction(arma::vec &x, std::vector<FEAT> &FeatsDATA, std::vector<FEAT> &AnchorsDATA, int type, int idx, CAM &camera_parameters, parameters &par, arma::mat &Rr2c,arma::vec::fixed<3> &t_c2r, arma::vec::fixed<2> &hi, arma::vec::fixed<2> &zi, arma::mat::fixed<2,2> &Ri, arma::mat &Hi )
{
  FeatPrediction(
    x, FeatsDATA, AnchorsDATA, type, idx, camera_parameters, par, Rr2c, t_c2r,
    hi, zi, Ri, Hi, false);
}

// Fill observation blocks without allocating a dense 2×n Jacobian.
// has_landmark is true for augmented XYZ features; false for anchors (robot-only Hi).
void FeatPrediction_blocks(
  arma::vec & x, std::vector<FEAT> & FeatsDATA, std::vector<FEAT> & AnchorsDATA,
  int type, int idx, CAM & camera_parameters, parameters & par,
  arma::mat & Rr2c, arma::vec::fixed<3> & t_c2r,
  arma::vec::fixed<2> & hi, arma::vec::fixed<2> & zi, arma::mat::fixed<2, 2> & Ri,
  arma::mat::fixed<2, 13> & duv_dx, arma::mat::fixed<2, 3> & duv_dy,
  bool & has_landmark, int & landmark_idx_i, bool use_quaternion)
{
  if (type == 0) {
    landmark_idx_i = FeatsDATA[idx].idx_i_state;
    const int idx_f = FeatsDATA[idx].idx_f_state;
    arma::vec::fixed<3> pxyz = x.subvec(landmark_idx_i, idx_f);
    Jac_visual_uv_XYZ(
      pxyz, x, camera_parameters, Rr2c, t_c2r, duv_dx, duv_dy,
      par.Visual_update_attitude_update, use_quaternion);
    FeatsDATA[idx].duv_dx = duv_dx;
    FeatsDATA[idx].duv_dy = duv_dy;
    hi(0) = FeatsDATA[idx].PredictedPoint.x;
    hi(1) = FeatsDATA[idx].PredictedPoint.y;
    zi(0) = FeatsDATA[idx].MatchedPoint.x;
    zi(1) = FeatsDATA[idx].MatchedPoint.y;
    Ri.zeros();
    Ri(0, 0) = pow(par.Sigma_cam_uv, 2);
    Ri(1, 1) = pow(par.Sigma_cam_uv, 2);
    has_landmark = true;
  } else if (type == 1) {
    arma::vec::fixed<3> pxyz = AnchorsDATA[idx].AnchorState;
    Jac_visual_uv_XYZ(
      pxyz, x, camera_parameters, Rr2c, t_c2r, duv_dx, duv_dy,
      par.Visual_update_attitude_update, use_quaternion);
    AnchorsDATA[idx].duv_dx = duv_dx;
    hi(0) = AnchorsDATA[idx].PredictedPoint.x;
    hi(1) = AnchorsDATA[idx].PredictedPoint.y;
    zi(0) = AnchorsDATA[idx].MatchedPoint.x;
    zi(1) = AnchorsDATA[idx].MatchedPoint.y;
    Ri.zeros();
    Ri(0, 0) = pow(par.Sigma_cam_uv_anchors, 2);
    Ri(1, 1) = pow(par.Sigma_cam_uv_anchors, 2);
    has_landmark = false;
    landmark_idx_i = -1;
  }
}

void FeatPrediction(arma::vec &x, std::vector<FEAT> &FeatsDATA, std::vector<FEAT> &AnchorsDATA, int type, int idx, CAM &camera_parameters, parameters &par, arma::mat &Rr2c,arma::vec::fixed<3> &t_c2r, arma::vec::fixed<2> &hi, arma::vec::fixed<2> &zi, arma::mat::fixed<2,2> &Ri, arma::mat &Hi, bool use_quaternion )
{
  arma::mat::fixed<2, 13> duv_dx;
  arma::mat::fixed<2, 3> duv_dy;
  bool has_landmark = false;
  int landmark_idx_i = -1;
  FeatPrediction_blocks(
    x, FeatsDATA, AnchorsDATA, type, idx, camera_parameters, par, Rr2c, t_c2r,
    hi, zi, Ri, duv_dx, duv_dy, has_landmark, landmark_idx_i, use_quaternion);

  const int x_len = static_cast<int>(x.size());
  Hi.zeros(2, x_len);
  Hi(arma::span(0, 1), arma::span(0, 12)) = duv_dx;
  if (has_landmark) {
    Hi(arma::span(0, 1), arma::span(landmark_idx_i, landmark_idx_i + 2)) = duv_dy;
  }
}

//--------------------------------------------------------------------------------
// This function returns the predicted visual measurement (hi) for the idx-feature/anchor
// Rodrigo M. 2022
arma::vec::fixed<2> FeatPrediction_only_hi(arma::vec &xi, std::vector<FEAT> &FeatsDATA,std::vector<FEAT> &AnchorsDATA,int type, int idx,CAM &camera_parameters, parameters &par, arma::mat &Rc2r,arma::vec::fixed<3> &t_c2r, bool use_quaternion)
{   
    arma::vec::fixed<2> hi;
    arma::mat::fixed<3, 3> Rn2r;
    if (use_quaternion) {
      if (!localslam::rn2r_from_quaternion_state(xi, Rn2r)) {
        hi.fill(-1.0);
        return hi;
      }
    } else {
      double Ra2b[9];
      Euler_to_Ra2b_colum_major(xi(1), xi(2), xi(3), Ra2b);
      Rn2r = arma::mat::fixed<3, 3>(Ra2b);
    }
    arma::mat::fixed<3,3> Rr2n = Rn2r.t();
    arma::mat::fixed<3,3> Rc2n = Rr2n*Rc2r;
    arma::mat::fixed<3,3> Rn2c = Rc2n.t();
    arma::vec::fixed<3> Tn2c = xi.subvec(7,9) + Rr2n*t_c2r;
    arma::vec::fixed<3> pxyz =
      (type == 0) ? arma::vec::fixed<3>(xi.subvec(FeatsDATA[idx].idx_i_state, FeatsDATA[idx].idx_f_state))
                  : AnchorsDATA[idx].AnchorState;
    arma::vec::fixed<3> pc = Rn2c*(pxyz - Tn2c);
    arma::mat::fixed<2,3> duv_dPc;
    cv::Point2d uvd = Projection_model(pc,1,false,camera_parameters,duv_dPc );
    hi(0) = uvd.x;
    hi(1) = uvd.y;
    (void)par;
    return hi;
}

//--------------------------------------------------------------------------------
// This function returns the index of features and anchors (z_th_f and z_th_f) whose innovation is below a treshold
// Also returns the mumber of matches (num_IC_matches) and a number for hypothesis support (num_IC_matches)
// Rodrigo M. 2022
void Find_matches_below_a_treshold(arma::vec &xi,std::vector<FEAT> &FeatsDATA, std::vector<FEAT> &AnchorsDATA, CAM &camera_parameters, parameters &par,arma::mat &Rc2r,arma::vec::fixed<3> &t_c2r,int &hypothesis_support, std::vector<int> &z_th_f,std::vector<int> &z_th_a, int &num_IC_matches, double &threshold_f,double &threshold_a, bool use_quaternion)
{
    hypothesis_support = 0;
    num_IC_matches = 0;
    
    // for feats
    for(int i = 0; i < FeatsDATA.size(); i++)
    {
        if(FeatsDATA[i].matched == true)
        {   
            num_IC_matches++; // count number of matches for his frame

            arma::vec::fixed<2> hi;
            hi = FeatPrediction_only_hi(xi, FeatsDATA,AnchorsDATA,0, i,camera_parameters, par,Rc2r,t_c2r, use_quaternion);           
                      
            
            arma::vec::fixed<2> zi;
            zi(0) = FeatsDATA[i].MatchedPoint.x;
            zi(1) = FeatsDATA[i].MatchedPoint.y;

            arma::vec::fixed<2> inov = zi-hi;            
            
            double inov_s = inov(0)*inov(0) + inov(1)*inov(1);

            if ( sqrt(inov_s) < threshold_f )
            {
                hypothesis_support++;
                z_th_f.push_back(i);
            }
                      
            
        }
    }
   
    // for anchors
    
    for(int i = 0; i < AnchorsDATA.size(); i++)
    {
        if(AnchorsDATA[i].matched == true)
        {   
            num_IC_matches++; // count number of matches for his frame

            arma::vec::fixed<2> hi;
            hi = FeatPrediction_only_hi(xi, FeatsDATA,AnchorsDATA,1, i,camera_parameters, par,Rc2r,t_c2r, use_quaternion);
            
            
             arma::vec::fixed<2> zi;
            zi(0) = AnchorsDATA[i].MatchedPoint.x;
            zi(1) = AnchorsDATA[i].MatchedPoint.y;

            arma::vec::fixed<2> inov = zi-hi;            
            
            double inov_s = inov(0)*inov(0) + inov(1)*inov(1);

            if ( sqrt(inov_s) < threshold_a )
            {
                hypothesis_support++;
                z_th_a.push_back(i);
            }
        }
    } 


}
//--------------------------------------------------------------------------------
// 1-Point RANSAC: hypothesis and selection of low-innovation inliers
// returns the index of features and anchors (z_li_f and z_li_a)  
// Method adapted from paper: "1-Point RANSAC for EKF Filtering. Application to Real-Time Structure from Motion and Visual Odometry"
// to include visual updates from anchors
// Rodrigo M. 2022
void EKF::Visual_update_One_Point_ransac_hypotheses_e(std::vector<int> &z_li_f,std::vector<int> &z_li_a)
{  
         
  arma::mat::fixed<3,3> Rc2r = Rr2c.t();   


   double p_at_least_one_spurious_free = 0.99; // default value 
   // RANSAC threshold should have a low value (less than the standard
   // deviation of the filter measurement noise); as high innovation points
   // will be later rescued
   double threshold_f = PAR.Sigma_cam_uv/1.2;
   double threshold_a = PAR.Sigma_cam_uv_anchors/1.2;

   int n_hyp = 100; //1000 % initial number of iterations, will be updated
   int max_hypothesis_support = 0; // will be updated

   const bool prof = localslam::visual_profile::enabled();
   const auto t_hyp_all = prof ? std::chrono::steady_clock::now()
                               : std::chrono::steady_clock::time_point{};
   double hyp_matrix_ms = 0.0;
   int hyps_run = 0;
    
   for (int i = 0; i < n_hyp; i++)
   {   
        int type;
        int rnd_idx = select_random_match(FeatsDATA,AnchorsDATA,type); // get index of a random matched feat/anchor 
        //cout << rnd_idx << "  " << type << " N feats: " << FeatsDATA.size() << " N anchors: " << AnchorsDATA.size()<< endl;

       arma::vec::fixed<2> hi;
       arma::vec::fixed<2> zi;
       arma::mat::fixed<2,2> Ri;
       arma::mat::fixed<2, 13> duv_dx;
       arma::mat::fixed<2, 3> duv_dy;
       bool has_landmark = false;
       int landmark_idx_i = -1;
       const bool use_q = quaternion_corrections_active();
       FeatPrediction_blocks(
         x, FeatsDATA, AnchorsDATA, type, rnd_idx, cam_parameters, PAR, Rr2c, t_c2r,
         hi, zi, Ri, duv_dx, duv_dy, has_landmark, landmark_idx_i, use_q);

       arma::mat W;
       arma::mat::fixed<2, 2> Si;
       arma::mat K;
       const auto t_mat = prof ? std::chrono::steady_clock::now()
                               : std::chrono::steady_clock::time_point{};
       localslam::single_obs_hyp_gain_block(
         P, duv_dx, has_landmark ? &duv_dy : nullptr, has_landmark, landmark_idx_i, Ri,
         W, Si, K);
       if (prof) {
         hyp_matrix_ms += localslam::visual_profile::ms_since(t_mat);
       }
       arma::vec xi = x;
       xi = xi + K * (zi - hi);  // System vector update
       ++hyps_run;
       
       int hypothesis_support;
       std::vector<int> z_th_f; // index of matched features below a treshold
       std::vector<int> z_th_a; // index of matched anchors belos a trshold
       int num_IC_matches; 
       
       
      Find_matches_below_a_treshold(xi,FeatsDATA,AnchorsDATA,cam_parameters,PAR,Rc2r,t_c2r,hypothesis_support, z_th_f,z_th_a, num_IC_matches ,threshold_f,threshold_a, use_q);

     // cout << "num_IC_matches: " << num_IC_matches << " hypothesis_support: " << hypothesis_support << endl;

      if( hypothesis_support > max_hypothesis_support )
      {
          max_hypothesis_support = hypothesis_support;
          
          z_li_f = z_th_f;
          z_li_a = z_th_a;  

          double epsilon = 1 -((double)hypothesis_support/(double)num_IC_matches);

          n_hyp = ceil( log(1- p_at_least_one_spurious_free)/log(1-(1-epsilon)) );

         // cout << epsilon << endl; 
         // cout << n_hyp << endl;

          if (n_hyp == 0)
          {
              break;
          }  

      }  


   }

   if (prof) {
     localslam::visual_profile::note_ransac_hyp(
       localslam::visual_profile::ms_since(t_hyp_all), hyp_matrix_ms, hyps_run);
   }
}

//--------------------------------------------------------------------------------
// 1-Point RANSAC: update system state using inliers amtches
// Method adapted from paper: "1-Point RANSAC for EKF Filtering. Application to Real-Time Structure from Motion and Visual Odometry"
// to include visual updates from anchors
// Rodrigo M. 2022
void EKF::Visual_update_One_Point_ransac_e(std::vector<int> &z_lx_f,std::vector<int> &z_lx_a)
{
    const int n_obs = static_cast<int>(z_lx_f.size() + z_lx_a.size());
    if (n_obs == 0) {
      return;
    }

    std::vector<localslam::VisualObsBlock> obs;
    obs.reserve(static_cast<size_t>(n_obs));
    const double r_f = pow(PAR.Sigma_cam_uv, 2);
    const double r_a = pow(PAR.Sigma_cam_uv_anchors, 2);
    const bool use_q = quaternion_corrections_active();

    // Preserve existing ordering: features then anchors.
    for (int i = 0; i < static_cast<int>(z_lx_f.size()); ++i) {
      const int i_feat = z_lx_f[i];
      const int idx_i = FeatsDATA[i_feat].idx_i_state;
      const int idx_f = FeatsDATA[i_feat].idx_f_state;
      arma::vec::fixed<3> pxyz = x.subvec(idx_i, idx_f);
      localslam::VisualObsBlock b;
      Jac_visual_uv_XYZ(
        pxyz, x, cam_parameters, Rr2c, t_c2r, b.Hr, b.Hm,
        PAR.Visual_update_attitude_update, use_q);
      b.has_landmark = true;
      b.landmark_idx_i = idx_i;
      b.inov(0) = FeatsDATA[i_feat].MatchedPoint.x - FeatsDATA[i_feat].PredictedPoint.x;
      b.inov(1) = FeatsDATA[i_feat].MatchedPoint.y - FeatsDATA[i_feat].PredictedPoint.y;
      b.r00 = r_f;
      b.r11 = r_f;
      obs.push_back(b);
    }
    for (int i = 0; i < static_cast<int>(z_lx_a.size()); ++i) {
      const int i_anchor = z_lx_a[i];
      arma::vec::fixed<3> pxyz = AnchorsDATA[i_anchor].AnchorState;
      localslam::VisualObsBlock b;
      Jac_visual_uv_XYZ(
        pxyz, x, cam_parameters, Rr2c, t_c2r, b.Hr, b.Hm,
        PAR.Visual_update_attitude_update, use_q);
      b.has_landmark = false;
      b.landmark_idx_i = -1;
      b.inov(0) =
        AnchorsDATA[i_anchor].MatchedPoint.x - AnchorsDATA[i_anchor].PredictedPoint.x;
      b.inov(1) =
        AnchorsDATA[i_anchor].MatchedPoint.y - AnchorsDATA[i_anchor].PredictedPoint.y;
      b.r00 = r_a;
      b.r11 = r_a;
      obs.push_back(b);
    }

    localslam::structured_visual_batch_correct(x, P, obs);
    (void)apply_post_correction_quaternion_normalization();
}


//--------------------------------------------------------------------------------
// 1-Point RANSAC: "Rescue" high-innovation inliers
// returns the index of features and anchors (z_hi_f and z_hi_a) rescued
// Method adapted from paper: "1-Point RANSAC for EKF Filtering. Application to Real-Time Structure from Motion and Visual Odometry"
// to include visual updates from anchors
// Rodrigo M. 2022
void EKF::Visual_update_One_Point_ransac_rescue_hi_inliers_e(std::vector<int> &z_li_f,std::vector<int> &z_li_a,std::vector<int> &z_hi_f,std::vector<int> &z_hi_a )
{
  double chi2inv_2_95 = 9.2103;
  
arma::mat::fixed<3,3> Rc2r = Rr2c.t();   
   
   int n_matched_f_a = 0;
  // for feats
   for (int i = 0; i < FeatsDATA.size(); i++)
   {
      if(FeatsDATA[i].matched == true)
      {   
          n_matched_f_a++;
          // if the matched feture is not already considered as a low-innovation one
          if ( std::find(z_li_f.begin(), z_li_f.end(), i) == z_li_f.end() )
          {

              arma::vec::fixed<2> hi;
              arma::vec::fixed<2> zi;
              arma::mat::fixed<2,2> Ri;
              arma::mat::fixed<2, 13> duv_dx;
              arma::mat::fixed<2, 3> duv_dy;
              bool has_landmark = false;
              int landmark_idx_i = -1;
              FeatPrediction_blocks(
                x, FeatsDATA, AnchorsDATA, 0, i, cam_parameters, PAR, Rr2c, t_c2r,
                hi, zi, Ri, duv_dx, duv_dy, has_landmark, landmark_idx_i,
                quaternion_corrections_active());
              arma::mat::fixed<2, 2> Si;
              localslam::single_obs_innovation_cov_block(
                P, duv_dx, has_landmark ? &duv_dy : nullptr, has_landmark,
                landmark_idx_i, Ri, Si);
              arma::vec::fixed<2> v = zi - hi;

              double si = arma::as_scalar(v.t() * arma::inv(Si) * v);

              if (si < chi2inv_2_95)
              {
                 z_hi_f.push_back(i); 
              }

          } // if ( std::find(z_li_f.begin(), z_li_f.end(), i) == z_li_f.end() )      

      } // if(FeatsDATA[i].matched == true)

    } // for (int i = 0; i < FeatsDATA.size(); i++)

    // for anchors
    for (int i = 0; i < AnchorsDATA.size(); i++)
    {
      if(AnchorsDATA[i].matched == true)
      {   
          n_matched_f_a++;            
          // if the matched feture is not already considered as a low-innovation one
          if ( std::find(z_li_a.begin(), z_li_a.end(), i) == z_li_a.end() )
          {
              arma::vec::fixed<2> hi;
              arma::vec::fixed<2> zi;
              arma::mat::fixed<2,2> Ri;
              arma::mat::fixed<2, 13> duv_dx;
              arma::mat::fixed<2, 3> duv_dy;
              bool has_landmark = false;
              int landmark_idx_i = -1;
              FeatPrediction_blocks(
                x, FeatsDATA, AnchorsDATA, 1, i, cam_parameters, PAR, Rr2c, t_c2r,
                hi, zi, Ri, duv_dx, duv_dy, has_landmark, landmark_idx_i,
                quaternion_corrections_active());
              arma::mat::fixed<2, 2> Si;
              localslam::single_obs_innovation_cov_block(
                P, duv_dx, has_landmark ? &duv_dy : nullptr, has_landmark,
                landmark_idx_i, Ri, Si);
              arma::vec::fixed<2> v = zi - hi;

              double si = arma::as_scalar(v.t() * arma::inv(Si) * v);

              if (si < chi2inv_2_95)
              {
                 z_hi_a.push_back(i); 
              }

          } // if ( std::find(z_li_f.begin(), z_li_f.end(), i) == z_li_f.end() )      

      } // if(FeatsDATA[i].matched == true)

    } // for (int i = 0; i < FeatsDATA.size(); i++)


    //int n_updated_feats = z_li_f.size() + z_li_a.size() + z_hi_f.size() + z_hi_a.size();

    //cout << "rejected matches: " << n_matched_f_a - n_updated_feats << "/" <<  n_matched_f_a << endl;



}