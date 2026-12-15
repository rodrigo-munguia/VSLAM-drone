#ifndef COMPOSITION__PLOT_COMPONENT2_HPP_
#define COMPOSITION__PLOT_COMPONENT2_HPP_

#include "visibility_control.h"
#include "rclcpp/rclcpp.hpp"
#include "interfaces/srv/simple_serv.hpp"
#include "interfaces/msg/frame.hpp"
#include "interfaces/msg/lslam.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/polygon_stamped.hpp"
#include "sensor_msgs/msg/image.hpp"
#include <map>
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#include <stdio.h>
#define GL_SILENCE_DEPRECATION
#if defined(IMGUI_IMPL_OPENGL_ES2)
#include <GLES2/gl2.h>
#endif
#include <GLFW/glfw3.h>
#include <armadillo>
#include <opencv2/core.hpp>
#include "logger.hpp"
#include <atomic>
#include <mutex>
#include <thread>
#include <vector>
#include <string>

using namespace std;

struct RobotState {
    arma::vec3 position;
    arma::vec3 orientation;  // roll, pitch, yaw (radians)
    arma::vec3 velocity;

    RobotState()
        : position(arma::vec3({0, 0, 0})),
          orientation(arma::vec3({0, 0, 0})),
          velocity(arma::vec3({0, 0, 0})) {}
};

namespace plot2
{

/**
 * Data ownership (A9 / G4 workflow / Jazzy):
 *   nav_msgs/Odometry     → estimated pose / twist (public odom parent)
 *   nav_msgs/Path         → estimated local trajectory (same snapshots as odometry)
 *   sensor_msgs/PointCloud2 → current local landmarks (feats+anchors merged)
 *   global_keyframes Path → Global SLAM body-origin keyframes (public odom; optional)
 *   global_landmarks cloud → Global SLAM sparse landmarks (public odom; optional)
 *   interfaces/Lslam      → image feature overlays + radius_uncertainty only
 *   interfaces/Frame      → camera image
 *   geometry_msgs/PointStamped GT_topic → same public-odom GT as /ground_truth/path
 *     parent (webotbridge fixed yaw0 map). Viewer latches an origin when SLAM
 *     starts; no extra D / attitude transform.
 *
 * Common display frame: odometry parent (odom), +up public convention.
 * Do not also accumulate trajectory from Odometry when Path is consumed.
 * Do not also draw custom Gmap when standard global Path/cloud are used.
 * Path/cloud do not carry session/epoch; empty messages clear global display.
 */

class PLOTscene2 : public rclcpp::Node
{
public:
  COMPOSITION_PUBLIC
  explicit PLOTscene2(const rclcpp::NodeOptions & options);

  ~PLOTscene2();

private:
  thread plot_loop_;
  void PLOT_LOOP();

  // Standard (A2/A4) + optional Global SLAM (G4)
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_Odom_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr sub_Path_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_Landmarks_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr sub_GlobalPath_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_GlobalLandmarks_;
  // Custom (narrow): image + feature overlays + radius; GT
  rclcpp::Subscription<interfaces::msg::Frame>::SharedPtr sub_Frame_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_image_;
  rclcpp::Subscription<geometry_msgs::msg::PolygonStamped>::SharedPtr sub_image_tracks_;
  struct StandardImage {
    cv::Mat bgr;
    std::string frame_id;
  };
  std::map<int64_t, StandardImage> standard_images_;
  std::map<int64_t, geometry_msgs::msg::PolygonStamped> standard_tracks_;
  int64_t displayed_stamp_{-1};
  rclcpp::Subscription<interfaces::msg::Lslam>::SharedPtr sub_lslam_data_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr sub_Gps_;

  rclcpp::Service<interfaces::srv::SimpleServ>::SharedPtr srv_plot_;
  void Handle_plot_service(
    const std::shared_ptr<interfaces::srv::SimpleServ::Request> request,
    std::shared_ptr<interfaces::srv::SimpleServ::Response> response);

  std::vector<arma::vec3> positions_;
  std::vector<arma::vec3> gt_;
  std::vector<arma::vec3> mapFeat_;
  std::vector<arma::vec3> mapAnchor_;
  std::vector<arma::vec3> global_positions_;
  std::vector<arma::vec3> global_landmarks_;
  bool subscribe_global_outputs_{false};

  std::vector<arma::vec2> img_matched_feats_;
  std::vector<arma::vec2> img_unmatched_feats_;
  std::vector<arma::vec2> img_matched_anchors_;
  std::vector<arma::vec2> img_unmatched_anchors_;

  std::mutex data_mutex_;
  std::atomic<bool> running_;
  std::atomic<bool> lslamstarted_;

  RobotState RobotState_;
  RobotState RobotStateGT_;
  double radius_uncertainty_{0.0};

  mutable std::mutex frame_mutex_;
  mutable cv::Mat latest_frame_;
  mutable bool new_frame_available_ = false;

  mutable GLuint latest_texture_id_ = 0;
  mutable int latest_img_width_ = 0;
  mutable int latest_img_height_ = 0;

  bool capture_frames_ = false;

  // Keyboard/service-driven view state (shared across plot panes)
  std::mutex view_mutex_;
  float view_scale_{10.0f};
  ImVec2 pan_xy_{0, 0};
  ImVec2 pan_xz_{0, 0};
  ImVec2 pan_zy_{0, 0};
  int active_view_{1};  // 1=xy, 2=xz, 3=yz
  bool clear_request_{false};
  double distance_traveled_xy;

  void Frame_callback(const interfaces::msg::Frame & msg) const;
  void lslam_data_callback(const interfaces::msg::Lslam & msg);
  void GT_callback(const geometry_msgs::msg::PointStamped & msg);
  void Odometry_callback(const nav_msgs::msg::Odometry & msg);
  void Path_callback(const nav_msgs::msg::Path & msg);
  void Landmarks_callback(const sensor_msgs::msg::PointCloud2 & msg);
  void GlobalPath_callback(const nav_msgs::msg::Path & msg);
  void GlobalLandmarks_callback(const sensor_msgs::msg::PointCloud2 & msg);

  void draw_plot(
    const std::vector<arma::vec3>& positions_, const std::vector<arma::vec3>& gt_,
    const std::vector<arma::vec3>& feats_, const std::vector<arma::vec3>& anchors_,
    const std::vector<arma::vec3>& global_path_,
    const std::vector<arma::vec3>& global_landmarks_);
  void draw_plot_xz(
    const std::vector<arma::vec3>& positions_, const std::vector<arma::vec3>& gt_,
    const std::vector<arma::vec3>& feats_, const std::vector<arma::vec3>& anchors_,
    const std::vector<arma::vec3>& global_path_,
    const std::vector<arma::vec3>& global_landmarks_);
  void draw_plot_zy(
    const std::vector<arma::vec3>& positions_, const std::vector<arma::vec3>& gt_,
    const std::vector<arma::vec3>& feats_, const std::vector<arma::vec3>& anchors_,
    const std::vector<arma::vec3>& global_path_,
    const std::vector<arma::vec3>& global_landmarks_);
  void draw_quad(const RobotState &robotState_, const RobotState &robotStateGT_);
  void draw_frame_window(const std::vector<arma::vec2>& matchedFeats_,const std::vector<arma::vec2>& unmatchedFeats_,const std::vector<arma::vec2>& matchedAnchors_,const std::vector<arma::vec2>& unmatchedAnchors_);

  void get_positions(std::vector<arma::vec3>& out);
  void get_gt(std::vector<arma::vec3>& out);
  void get_localMap(std::vector<arma::vec3>& out1, std::vector<arma::vec3>& out2);
  void get_global_geometry(
    std::vector<arma::vec3>& path_out, std::vector<arma::vec3>& landmarks_out);
  bool get_robot_state(RobotState &out);
  void get_robot_stateGT(RobotState &out);
  void get_FramePoints(std::vector<arma::vec2>& mf, std::vector<arma::vec2>& uf,std::vector<arma::vec2>& ma, std::vector<arma::vec2>& ua);

  void save_screen_shoot();
  void apply_clear_if_requested();

  void setParameters();
  string label_logs;
};

}  // namespace plot2

#endif  // COMPOSITION__PLOT_COMPONENT2_HPP_
