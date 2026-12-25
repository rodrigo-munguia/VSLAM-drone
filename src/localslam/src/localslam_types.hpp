#ifndef LOCAL_SLAM_TYPES_H
#define LOCAL_SLAM_TYPES_H

/*---------------------------------------------------
Rodrigo Munguía 2020.

Get data from data base
-----------------------------------------------------
*/
#include <array>
#include <cstdint>
#include <string>
#include "opencv2/opencv.hpp"
#include <fstream>
#include <algorithm>
#include <sstream>
#include <armadillo>
#include "timestamp.hpp"
//#include "parameters.hpp"

using namespace std;
using namespace cv;



// gps data
struct GPS
{
   long int time{0};
   TimestampNs time_ns{};  // TIME-B1 acquisition precision
   double lat;
   double lon;
   double alt;
   int sat;     
};

// barometer (raw) data
struct BAR 
{
    long int time{0};
    TimestampNs time_ns{};
    double pressure;
    double temp;
};
// Altitude  data
struct ALT
{
    long int time{0};
    TimestampNs time_ns{};
    double altitude; //  (meters)
};


// Range (sonar) data
struct RANGE
{
    long int time{0};
    TimestampNs time_ns{};
    double range;
    double volt;
};

// Visual data
struct FRAME
{
    long int time{0};
    TimestampNs time_ns{};
    string image_file;
    cv::Mat image;
    double range;
    string range_type;
};

struct ATT
{
    long int time{0};
    TimestampNs time_ns{};
    float roll{0.f};
    float pitch{0.f};
    float yaw{0.f};
    /** Optional nav→body WXYZ from quat-native ingress (A7b). */
    float qw{1.f};
    float qx{0.f};
    float qy{0.f};
    float qz{0.f};
    bool has_quat{false};
};

struct SPD
{
    long int time{0};
    TimestampNs time_ns{};
    float speedX; //  
    float speedY;
    float speedZ;
};

struct ODOD
{
    long int time{0};
    TimestampNs time_ns{};
    int TicksRight;
    int TicksLeft;
};

struct ODOV
{
    long int time{0};
    TimestampNs time_ns{};
    float linear_vel;
    float angular_vel;
    
};

struct RANGETOBASE
{
    long int time{0};
    TimestampNs time_ns{};
    double range; //  (meters)
};

/** A3 — External horizontal position already converted to internal nav XY. */
struct POS_XY
{
    long int time{0};
    TimestampNs time_ns{};
    double x{0.0};  // internal nav x (meters)
    double y{0.0};  // internal nav y (meters)
};

/** Assign legacy ms + ns acquisition fields together. */
inline void assign_acquisition_time(long int & ms, TimestampNs & ns, TimestampNs t)
{
  ns = t;
  ms = t.valid ? t.to_ms() : 0;
}

// struct for storing data from sensors
struct DATA
{   
   string data_type;
   long int time{0};           // legacy ms (compatibility)
   TimestampNs time_ns{};      // TIME-B1 full-precision acquisition time
   GPS gps;
   BAR bar;
   RANGE range;
   FRAME frame;
   ALT alt;
   ATT att;
   SPD spd;
   ODOD odod;
   ODOV odov;
   RANGETOBASE rangetobase;
   POS_XY pos_xy;
};

/** Prefer modality time_ns when valid; else DATA.time_ns; else FromMs(DATA.time). */
inline TimestampNs data_acquisition_time(const DATA & dat)
{
  if (dat.data_type == "frame" && dat.frame.time_ns.valid) {
    return dat.frame.time_ns;
  }
  if (dat.data_type == "attitude" && dat.att.time_ns.valid) {
    return dat.att.time_ns;
  }
  if (dat.data_type == "alt" && dat.alt.time_ns.valid) {
    return dat.alt.time_ns;
  }
  if (dat.data_type == "range" && dat.range.time_ns.valid) {
    return dat.range.time_ns;
  }
  if (dat.data_type == "speed" && dat.spd.time_ns.valid) {
    return dat.spd.time_ns;
  }
  if (dat.data_type == "rangetobase" && dat.rangetobase.time_ns.valid) {
    return dat.rangetobase.time_ns;
  }
  if (dat.data_type == "odometry_diff" && dat.odod.time_ns.valid) {
    return dat.odod.time_ns;
  }
  if (dat.data_type == "odometry_vw" && dat.odov.time_ns.valid) {
    return dat.odov.time_ns;
  }
  if (dat.data_type == "gps" && dat.gps.time_ns.valid) {
    return dat.gps.time_ns;
  }
  if (dat.data_type == "pos_xy" && dat.pos_xy.time_ns.valid) {
    return dat.pos_xy.time_ns;
  }
  if (dat.time_ns.valid) {
    return dat.time_ns;
  }
  // Ms-only fallback: treat carried ms as valid (including zero) when data_type set.
  if (!dat.data_type.empty() && dat.data_type != "null") {
    return TimestampNs::FromMs(dat.time);
  }
  return TimestampNs::Invalid();
}

struct POINT3d
{
    double x;
    double y;
    double z;
};

struct LOCALSLAM_DATA
{
    vector<double> robot_state;
    arma::vec::fixed<3> t_c2r;  // camera to robot position vector
    arma::mat::fixed<3,3> Rr2c; // robot to camera rotation matrix 
    arma::vec::fixed<3> r_N; // position of the robot, expressed in the navigation frame 
    arma::mat::fixed<3,3> Rn2r; // navigation to robot rotation matrix
    vector<POINT3d> map_state;
    vector<POINT3d> map_anchors;
    vector<POINT3d> matched_img_feats;
    vector<POINT3d> unmatched_img_feats;
    vector<POINT3d> matched_img_anchors;
    vector<POINT3d> unmatched_img_anchors;
    double radius_uncertainty;

};

struct POS_UPDATE
{
    bool pos_update_available{false};
    arma::vec::fixed<3> delta_pos_update;
    string type;
    /** G6d: "ba" | "tag_loop" | "visual_loop" (empty allowed for legacy). */
    string source;
    // G3 identity captured at service admission; re-checked at EKF apply.
    std::array<uint8_t, 16> session_id{};
    uint64_t epoch_id{0};
    uint64_t keyframe_id{0};
    uint64_t correction_id{0};

    // G5/G6a: filled by EKF worker; service waits on cv (mutex_pos_update).
    bool result_ready{false};
    bool result_applied{false};
    arma::vec::fixed<3> applied_delta;
    std::string outcome;  // applied | gated_noop | reset_before_apply | cancelled | ...
    /** LC-CONSISTENCY-A3: Local generation watermark at apply outcome. */
    uint64_t result_last_generated_kf_id{0};
    /** G6a: set under mutex on service timeout while still pending — worker must not mutate. */
    bool cancel_requested{false};
};

    


#endif
