#include "ekf.hpp"
#include "visual_profile.hpp"
#include "ekf_visual_shared_orb.hpp"
#include "../../common/anms/anms.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <numeric>



void EKF::begin_visual_frame_orb_pool(FRAME * frame)
{
  ++visual_frame_seq_;
  frame_orb_pool_ = localslam::FrameOrbPool{};
  frame_orb_pool_.image_seq = visual_frame_seq_;
  (void)frame;
}

void EKF::ensure_shared_orb_pool(FRAME * frame, bool charge_to_init)
{
  constexpr int kNfeat = 1000;
  if (frame_orb_pool_.valid && frame_orb_pool_.shared_extract &&
      frame_orb_pool_.image_seq == visual_frame_seq_ &&
      frame_orb_pool_.nfeatures_requested == kNfeat) {
    return;
  }
  if (frame == nullptr || frame->image.empty()) {
    frame_orb_pool_.valid = false;
    return;
  }
  using clock = std::chrono::steady_clock;
  const bool prof = localslam::visual_profile::enabled();
  const auto t0 = clock::now();
  cv::Ptr<cv::ORB> orb =
    cv::ORB::create(kNfeat, 1.2f, 8, 16, 0, 2, cv::ORB::FAST_SCORE, 31, 5);
  frame_orb_pool_.keypoints.clear();
  frame_orb_pool_.descriptors.release();
  orb->detectAndCompute(
    frame->image, cv::Mat(), frame_orb_pool_.keypoints, frame_orb_pool_.descriptors);
  frame_orb_pool_.valid = !frame_orb_pool_.keypoints.empty() &&
                          !frame_orb_pool_.descriptors.empty() &&
                          static_cast<int>(frame_orb_pool_.keypoints.size()) ==
                            frame_orb_pool_.descriptors.rows;
  frame_orb_pool_.shared_extract = frame_orb_pool_.valid;
  frame_orb_pool_.nfeatures_requested = kNfeat;
  frame_orb_pool_.image_seq = visual_frame_seq_;
  if (prof) {
    const double ms = localslam::visual_profile::ms_since(t0);
    if (charge_to_init) {
      localslam::visual_profile::note_detect_init_ms(ms);
    } else {
      localslam::visual_profile::note_detect_match_ms(ms);
    }
    localslam::visual_profile::note_shared_orb_extract(true);
    localslam::visual_profile::note_orb_extract_count(
      static_cast<int>(frame_orb_pool_.keypoints.size()));
  }
}

void EKF::select_init_from_shared_pool(
  FRAME * frame,
  std::vector<cv::KeyPoint> & Points,
  cv::Mat & Descriptors)
{
  Points.clear();
  Descriptors.release();
  ensure_shared_orb_pool(frame, true);
  if (!frame_orb_pool_.valid) {
    return;
  }
  // Carry pool row indices in KeyPoint::class_id through SSC / Remove_close_points
  // (copies preserve class_id; avoid float coordinate re-association).
  std::vector<int> order(frame_orb_pool_.keypoints.size());
  std::iota(order.begin(), order.end(), 0);
  std::sort(order.begin(), order.end(), [&](int a, int b) {
    return frame_orb_pool_.keypoints[static_cast<size_t>(a)].response >
           frame_orb_pool_.keypoints[static_cast<size_t>(b)].response;
  });
  std::vector<cv::KeyPoint> sorted;
  sorted.reserve(order.size());
  for (int i : order) {
    cv::KeyPoint kp = frame_orb_pool_.keypoints[static_cast<size_t>(i)];
    kp.class_id = i;
    sorted.push_back(kp);
  }
  const int numRetPoints = PAR.Images_number_candidate_points_detected;
  std::vector<cv::KeyPoint> sscKP =
    Ssc(sorted, numRetPoints, 0.6f, frame->image.cols, frame->image.rows);

  std::vector<cv::KeyPoint> filtered;
  Remove_close_points(filtered, sscKP);

  std::vector<int> rows;
  rows.reserve(filtered.size());
  for (const auto & pk : filtered) {
    const int best = pk.class_id;
    if (best < 0 ||
        best >= static_cast<int>(frame_orb_pool_.keypoints.size()) ||
        best >= frame_orb_pool_.descriptors.rows) {
      continue;
    }
    Points.push_back(frame_orb_pool_.keypoints[static_cast<size_t>(best)]);
    rows.push_back(best);
  }
  if (localslam::visual_profile::enabled()) {
    localslam::visual_profile::note_init_excl_count(static_cast<int>(rows.size()));
  }
  if (rows.empty()) {
    return;
  }
  Descriptors.create(
    static_cast<int>(rows.size()), frame_orb_pool_.descriptors.cols,
    frame_orb_pool_.descriptors.type());
  for (size_t i = 0; i < rows.size(); ++i) {
    frame_orb_pool_.descriptors.row(rows[i]).copyTo(
      Descriptors.row(static_cast<int>(i)));
  }
}

//--------------------------------------------------------------------------
// 
arma::vec::fixed<3> EKF::Triangulate_sigle_3d_point(cv::Point2f &uv1d,cv::Point2f &uv2d,arma::mat::fixed<3,3> &Rn2c_1,arma::vec::fixed<3> &t_c2n_1,arma::mat::fixed<3,3> &Rn2c_2,arma::vec::fixed<3> &t_c2n_2 )
{   
    arma::mat::fixed<3,2> dhc_duvd;  
    arma::vec::fixed<3> hc_1 = Inverse_projection_model(uv1d,1,false, cam_parameters,dhc_duvd); // compute inverse projection model
    arma::vec::fixed<3> hc_2 = Inverse_projection_model(uv2d,1,false, cam_parameters,dhc_duvd); // compute inverse projection model
    
    arma::vec::fixed<3> hn_1 = Rn2c_1.t()*hc_1;
    arma::vec::fixed<3> hn_2 = Rn2c_2.t()*hc_2;
    
    arma::vec::fixed<3> el2 = t_c2n_1 - t_c2n_2;
    arma::vec::fixed<3> el1 = t_c2n_2 - t_c2n_1;

    float hn_1_norm = arma::norm(hn_1);
    float hn_2_norm = arma::norm(hn_2);
    float el_norm = arma::norm(el2);

    hn_1 = hn_1/hn_1_norm; // normalized vector (in the nav frame) pointing in the direction of the feature
    hn_2 = hn_2/hn_2_norm; // normalized vector (in the nav frame) pointing in the direction of the feature

    float gama =  acos( arma::as_scalar(hn_1.t()*(el1)) /el_norm   ); 
    float beta =  acos( arma::as_scalar(hn_2.t()*(el2)) /el_norm   ); 
    
    float alfa = 3.141592653589793 - (beta + gama);
    
    float d_i = (el_norm*sin(gama))/sin(alfa);
    
    arma::vec::fixed<3> pt; 
    if (d_i > 1)
    { 
       pt = t_c2n_2 + d_i*hn_2;
    }
    else
    {
       pt = {0,0,0};
    }    
    return pt;

}



//--------------------------------------------------------------------------------------
void EKF::Get_img_points_for_init_feats(FRAME *frame, vector<cv::KeyPoint>& Points, cv::Mat &Descriptors, vector<cv::Mat> &Patches_init, vector<cv::Mat> &Patches_match)
{
    using clock = std::chrono::steady_clock;
    const bool prof = localslam::visual_profile::enabled();
    const auto t_detect = clock::now();

    // Shared ORB1000 (production default): undelayed path consumes frame-local pool.
    // Delayed init retains the historical independent ORB path.
    if (shared_orb_mode_ == localslam::SharedOrbMode::Orb1000 &&
        PAR.Visual_init_feats_method == "undelayed_range") {
      select_init_from_shared_pool(frame, Points, Descriptors);
      if (prof) {
        // detect_init_ms already noted inside ensure_shared_orb_pool when extract runs.
        if (!frame_orb_pool_.shared_extract) {
          localslam::visual_profile::note_detect_init_ms(
            localslam::visual_profile::ms_since(t_detect));
        }
      }
      (void)Patches_init;
      (void)Patches_match;
      return;
    }

    vector<cv::KeyPoint> keyPoints;

    int fastThresh = 10; // Fast threshold. Usually this value is set to be in range [10,35]   
      
    cv::Ptr<cv::FeatureDetector> detector = cv::ORB::create(2000, 1.2f, 8, 16,0,2, cv::ORB::FAST_SCORE,31, 5);
    detector->detect(frame->image, keyPoints);    
    
    /*
    cv::Mat fastDetectionResults; //draw FAST detections
    cv::drawKeypoints(frame->image,Points,fastDetectionResults, cv::Scalar(94.0, 206.0, 165.0, 0.0));
    cv::namedWindow("FAST Detections", cv::WINDOW_AUTOSIZE);     
    cv::imshow( "FAST Detections", fastDetectionResults);
    int k = waitKey(1);
    */
    
    //----- Select strongest and spatially distributed keypoints 
        vector<float> responseVector;
        for (unsigned int i =0 ; i<keyPoints.size(); i++) responseVector.push_back(keyPoints[i].response);
        vector<int> Indx(responseVector.size()); 
        std::iota (std::begin(Indx), std::end(Indx), 0);
        cv::sortIdx(responseVector, Indx, cv::SORT_DESCENDING);
        vector<cv::KeyPoint> keyPointsSorted;
        for (unsigned int i = 0; i < keyPoints.size(); i++) keyPointsSorted.push_back(keyPoints[Indx[i]]);

        int numRetPoints = PAR.Images_number_candidate_points_detected; //choose exact number of return points
    
        float tolerance = 0.6; // tolerance of the number of return points

        vector<cv::KeyPoint> sscKP = Ssc(keyPointsSorted,numRetPoints,tolerance,frame->image.cols,frame->image.rows);
    //-----------------------------------    
    
    /*
    cv::Mat anmsResults; //draw FAST detections
    cv::drawKeypoints(frame->image,sscKP,anmsResults, cv::Scalar(94.0, 206.0, 165.0, 0.0));
    cv::namedWindow("anms keypoints", cv::WINDOW_AUTOSIZE);     
    cv::imshow( "anms keypoints", anmsResults);
    int k = waitKey(1);
    */

    Remove_close_points(Points, sscKP); // remove visual points that are to close to already mapped visual features

    detector->compute(frame->image, Points, Descriptors); // compute descriptors for Keypoints

    if (prof) {
      localslam::visual_profile::note_detect_init_ms(
        localslam::visual_profile::ms_since(t_detect));
    }

     
    int hp_init = PAR.Images_half_patch_size_when_initialized;
    int hp_match = PAR.Images_half_patch_size_when_matching;
    
    //cv::Mat rectResults; //
    //cv::drawKeypoints(frame->image,sscKP,rectResults, cv::Scalar(94.0, 206.0, 165.0, 0.0));
    
    /*
    for(int i = 0 ; i < Points.size(); i ++)
    {
       cv::Rect rect_init(Points[i].pt.x - hp_init, Points[i].pt.y - hp_init, hp_init*2, hp_init*2);
       cv::Rect rect_match(Points[i].pt.x - hp_match, Points[i].pt.y - hp_match, hp_match*2, hp_match*2);       
       
       cv::Mat patch_init(frame->image,rect_init);
       cv::Mat patch_match(frame->image,rect_match);

       Patches_init.push_back(patch_init);
       Patches_match.push_back(patch_match);
       //cv::rectangle(rectResults, rect_init, cv::Scalar(0, 255, 0));
    } 
    */
    //cv::namedWindow("patch keypoints", cv::WINDOW_AUTOSIZE);     
    //cv::imshow( "patch keypoints", rectResults);
    //int k = waitKey(1);

   

}



//---------------------------------------------------------------------------------------------------------
void EKF::Remove_close_points(vector<cv::KeyPoint>& output_KP, vector<cv::KeyPoint>&  input_KP)
{
    //-- remove visual points close to the image border
    int e_b = PAR.Images_half_patch_size_when_initialized + 1;
    for(int i = 0; i < input_KP.size(); i++)
    {
        if( (input_KP[i].pt.x < e_b)||(input_KP[i].pt.y < e_b)||(input_KP[i].pt.x > PAR.Mono_cam_img_cols-e_b)||(input_KP[i].pt.y > PAR.Mono_cam_img_rows-e_b)) 
        {

           input_KP.erase(input_KP.begin()+i);
           i--;  

        }            

    }

 


 //---- remove visual points close to already mapped visual features (or anchors)
 if (FeatsDATA.size() > 0 )
    {
        for(int i = 0; i < input_KP.size(); i++) // check each candidate point to be at a minimun distance from predicted features 
        {
            
            bool add = true;
            for(int j = 0; j < FeatsDATA.size(); j++)
            {
                double d =  sqrt( pow(input_KP[i].pt.x - FeatsDATA[j].PredictedPoint.x, 2) + pow(input_KP[i].pt.y - FeatsDATA[j].PredictedPoint.y, 2) );

                if (d < PAR.Images_minimun_distance_new_points)
                {
                    add = false;
                    break;
                }
            }
            for(int j = 0; j < AnchorsDATA.size(); j++ )
            {
                double d =  sqrt( pow(input_KP[i].pt.x - AnchorsDATA[j].PredictedPoint.x, 2) + pow(input_KP[i].pt.y -AnchorsDATA[j].PredictedPoint.y, 2) );
                if (d < PAR.Images_minimun_distance_new_points)
                {
                    add = false;
                    break;
                }

            }     

            if(add == true)
            {
                output_KP.push_back(input_KP[i]);
            }
        
        }

    
    }
    else
    {
        output_KP = input_KP;
    } 


}
//----------------------------------------------------------------------------------------------------------