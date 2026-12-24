#include "ros/vmt_visualization.hpp"

#include "aruco_diagnostics.hpp"
#include "marker_geometry.hpp"
#include "quat_math.hpp"
#include "ros/detection_reporting.hpp"
#include "ros/orientation_uncertainty_viz.hpp"
#include "ros/pose_covariance_ros.hpp"

#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/imgproc.hpp>
#include <sensor_msgs/image_encodings.hpp>

#include <cmath>
#include <algorithm>

namespace vmt
{
namespace
{

int marker_viz_id(const MarkerIdentity & id)
{
  // Stable positive int32 from identity.
  const std::size_t h = std::hash<MarkerIdentity>{}(id);
  return static_cast<int>(h & 0x7fffffff);
}

std_msgs::msg::ColorRGBA rgba(float r, float g, float b, float a = 1.f)
{
  std_msgs::msg::ColorRGBA c;
  c.r = r;
  c.g = g;
  c.b = b;
  c.a = a;
  return c;
}

geometry_msgs::msg::Point point3(double x, double y, double z)
{
  geometry_msgs::msg::Point p;
  p.x = x;
  p.y = y;
  p.z = z;
  return p;
}

void set_pose(
  geometry_msgs::msg::Pose & pose, const Vec3d & p, const Quatd & q)
{
  pose.position.x = p[0];
  pose.position.y = p[1];
  pose.position.z = p[2];
  pose.orientation.w = q[0];
  pose.orientation.x = q[1];
  pose.orientation.y = q[2];
  pose.orientation.z = q[3];
}

}  // namespace

bool build_annotated_image(
  const cv::Mat & source_image,
  const FrameProcessResult & frame,
  const VmtProcessor & processor,
  const CameraPose & camera,
  const CameraCalibration & calibration,
  const VisualizationConfig & config,
  cv::Mat & bgr_out)
{
  if (source_image.empty()) {
    return false;
  }
  if (source_image.type() == CV_8UC1) {
    cv::cvtColor(source_image, bgr_out, cv::COLOR_GRAY2BGR);
  } else if (source_image.type() == CV_8UC3) {
    bgr_out = source_image.clone();
  } else {
    return false;
  }

  // Actual detections (green).
  draw_marker_observations(bgr_out, frame.detections, cv::Scalar(0, 220, 0));

  // Pipeline status overlays: accepted vs rejected observation.
  for (const auto & obs : frame.observations) {
    if (obs.decoded_index < 0 ||
      obs.decoded_index >= static_cast<int>(frame.detections.size()))
    {
      continue;
    }
    const auto & det = frame.detections[static_cast<std::size_t>(obs.decoded_index)];
    cv::Point2f c(0, 0);
    for (const auto & pt : det.corners) {
      c += pt;
    }
    c *= 0.25f;
    const bool ok = obs.pipeline_status == ObservationPipelineStatus::Processed;
    const cv::Scalar col = ok ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 0, 255);
    cv::circle(bgr_out, c, 6, col, ok ? 2 : -1);
  }

  // Predicted projections of maintained tracks (distinct color).
  if (config.draw_predicted_tracks) {
    for (const auto & id : processor.tracks().identities()) {
      MarkerProjectionResult proj;
      if (processor.project_track(
          id, camera, calibration, proj, nullptr) != ProjectionStatus::Ok)
      {
        continue;
      }
      const MarkerTrack * tr = processor.tracks().track(id);
      const cv::Scalar col =
        (tr && tr->lifecycle == TrackLifecycle::Confirmed) ?
        cv::Scalar(255, 180, 0) : cv::Scalar(180, 180, 255);
      draw_marker_projection(bgr_out, proj, col);
      const std::string label = detection_id_string(id) +
        ((tr && tr->lifecycle == TrackLifecycle::Confirmed) ? " C" : " T");
      cv::putText(
        bgr_out, label,
        cv::Point(
          static_cast<int>(proj.centre_uv.x) + 4,
          static_cast<int>(proj.centre_uv.y) - 4),
        cv::FONT_HERSHEY_SIMPLEX, 0.4, col, 1, cv::LINE_AA);
    }
  }
  return true;
}

sensor_msgs::msg::Image annotated_image_to_msg(
  const cv::Mat & bgr,
  Timestamp image_stamp_ns,
  const std::string & optical_frame_id)
{
  std_msgs::msg::Header h;
  h.stamp = stamp_to_ros(image_stamp_ns);
  h.frame_id = optical_frame_id;
  cv_bridge::CvImage bridge(h, sensor_msgs::image_encodings::BGR8, bgr);
  return *bridge.toImageMsg();
}

visualization_msgs::msg::MarkerArray marker_array_delete_all(
  const std::string & frame_id,
  Timestamp stamp_ns)
{
  visualization_msgs::msg::MarkerArray arr;
  visualization_msgs::msg::Marker m;
  m.header.stamp = stamp_to_ros(stamp_ns);
  m.header.frame_id = frame_id;
  m.ns = "vmt";
  m.id = 0;
  m.action = visualization_msgs::msg::Marker::DELETEALL;
  arr.markers.push_back(m);
  return arr;
}

visualization_msgs::msg::MarkerArray tracks_to_marker_deletes(
  const std::vector<MarkerIdentity> & identities,
  const VisualizationConfig & config,
  Timestamp stamp_ns)
{
  visualization_msgs::msg::MarkerArray arr;
  const auto stamp = stamp_to_ros(stamp_ns);
  const char * ns_single[] = {
    "vmt_outline", "vmt_axes", "vmt_text", "vmt_cov"};
  for (const MarkerIdentity & id : identities) {
    const int base = marker_viz_id(id);
    for (const char * ns : ns_single) {
      visualization_msgs::msg::Marker m;
      m.header.stamp = stamp;
      m.header.frame_id = config.output_frame_id;
      m.ns = ns;
      m.id = base;
      m.action = visualization_msgs::msg::Marker::DELETE;
      arr.markers.push_back(m);
    }
    // Orientation uncertainty uses base*4 + axis index.
    for (int ai = 0; ai < 3; ++ai) {
      visualization_msgs::msg::Marker m;
      m.header.stamp = stamp;
      m.header.frame_id = config.output_frame_id;
      m.ns = "vmt_ori_unc";
      m.id = base * 4 + ai;
      m.action = visualization_msgs::msg::Marker::DELETE;
      arr.markers.push_back(m);
    }
  }
  return arr;
}

visualization_msgs::msg::MarkerArray tracks_to_marker_array(
  const std::vector<const MarkerTrack *> & tracks,
  const VisualizationConfig & config,
  Timestamp stamp_ns)
{
  visualization_msgs::msg::MarkerArray arr;
  const auto stamp = stamp_to_ros(stamp_ns);
  const double L = config.marker_side_length_m;
  const auto obj = square_marker_object_points(L);

  for (const MarkerTrack * tr : tracks) {
    if (tr == nullptr || !tr->ekf.initialized()) {
      continue;
    }
    const auto & st = tr->ekf.state();
    Quatd qn;
    if (!quat_normalize(st.q, qn)) {
      continue;
    }
    cv::Matx33d R;
    if (!quat_to_rotation_matrix(qn, R)) {
      continue;
    }
    const int base = marker_viz_id(tr->identity);
    const bool confirmed = tr->lifecycle == TrackLifecycle::Confirmed;
    // Amber/orange estimates (distinct from green ground-truth overlays).
    const auto color = confirmed ?
      rgba(0.95f, 0.55f, 0.05f) : rgba(0.95f, 0.85f, 0.15f);

    // Square outline in marker plane (physical; zero thickness).
    visualization_msgs::msg::Marker outline;
    outline.header.stamp = stamp;
    outline.header.frame_id = config.output_frame_id;
    outline.ns = "vmt_outline";
    outline.id = base;
    outline.type = visualization_msgs::msg::Marker::LINE_STRIP;
    outline.action = visualization_msgs::msg::Marker::ADD;
    outline.scale.x = std::max(1.0e-4, config.outline_line_width_m);
    outline.color = color;
    outline.pose.orientation.w = 1.0;
    for (int i = 0; i < 4; ++i) {
      const Vec3d pA(obj[static_cast<std::size_t>(i)].x,
        obj[static_cast<std::size_t>(i)].y,
        obj[static_cast<std::size_t>(i)].z);
      Vec3d pM;
      quat_rotate_vector(qn, pA, pM);
      pM = Vec3d(st.p[0] + pM[0], st.p[1] + pM[1], st.p[2] + pM[2]);
      outline.points.push_back(point3(pM[0], pM[1], pM[2]));
    }
    outline.points.push_back(outline.points.front());
    arr.markers.push_back(outline);

    // Orientation axes (marker frame → map).
    const double axis_len = 0.5 * L;
    visualization_msgs::msg::Marker axes;
    axes.header = outline.header;
    axes.ns = "vmt_axes";
    axes.id = base;
    axes.type = visualization_msgs::msg::Marker::LINE_LIST;
    axes.action = visualization_msgs::msg::Marker::ADD;
    axes.scale.x = 0.015;
    axes.pose.orientation.w = 1.0;
    const Vec3d origin = st.p;
    const Vec3d ex(R(0, 0), R(1, 0), R(2, 0));
    const Vec3d ey(R(0, 1), R(1, 1), R(2, 1));
    const Vec3d ez(R(0, 2), R(1, 2), R(2, 2));
    auto push_axis = [&](const Vec3d & dir, const std_msgs::msg::ColorRGBA & c) {
      axes.points.push_back(point3(origin[0], origin[1], origin[2]));
      axes.points.push_back(point3(
        origin[0] + axis_len * dir[0],
        origin[1] + axis_len * dir[1],
        origin[2] + axis_len * dir[2]));
      axes.colors.push_back(c);
      axes.colors.push_back(c);
    };
    push_axis(ex, rgba(1, 0, 0));
    push_axis(ey, rgba(0, 1, 0));
    push_axis(ez, rgba(0, 0, 1));
    arr.markers.push_back(axes);

    // Identity text.
    visualization_msgs::msg::Marker text;
    text.header = outline.header;
    text.ns = "vmt_text";
    text.id = base;
    text.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    text.action = visualization_msgs::msg::Marker::ADD;
    set_pose(text.pose, Vec3d(st.p[0], st.p[1], st.p[2] + 0.15 * L), quat_identity());
    text.scale.z = 0.12 * std::max(0.5, L);
    text.color = color;
    text.text = detection_id_string(tr->identity) +
      (confirmed ? " [C]" : " [T]");
    arr.markers.push_back(text);

    // Position covariance ellipsoid from 3×3 position block of ROS P
    // (marker-filter only; does not include navigation uncertainty).
    // RViz SPHERE scale = full diameters; a_i = k√λ_i → diameter 2 a_i.
    PoseCovarianceRosResult cov;
    const bool cov_ok = pose_covariance_7_to_ros6(qn, st.P, cov);
    if (config.draw_covariance_ellipsoid && cov_ok) {
      cv::Matx33d Ppos;
      for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
          Ppos(i, j) = cov.P_ros(i, j);
        }
      }
      cv::Mat evals, evecs;
      if (cv::eigen(cv::Mat(Ppos), evals, evecs) && evals.rows >= 3 &&
          evals.at<double>(0) >= -1e-12 && evals.at<double>(1) >= -1e-12 &&
          evals.at<double>(2) >= -1e-12) {
        visualization_msgs::msg::Marker ell;
        ell.header = outline.header;
        ell.ns = "vmt_cov";
        ell.id = base;
        ell.type = visualization_msgs::msg::Marker::SPHERE;
        ell.action = visualization_msgs::msg::Marker::ADD;
        // Eigenvectors as rows (OpenCV); map to quaternion via rotation matrix
        // columns = principal axes (descending eigenvalue order → z,y,x scale).
        cv::Matx33d Rm;
        for (int r = 0; r < 3; ++r) {
          for (int c = 0; c < 3; ++c) {
            Rm(c, r) = evecs.at<double>(r, c);  // column = eigenvector
          }
        }
        if (cv::determinant(Rm) < 0.0) {
          for (int r = 0; r < 3; ++r) {
            Rm(r, 2) = -Rm(r, 2);
          }
        }
        Quatd q_ell = quat_identity();
        // Convert R → quat (scalar-first) via standard Shepperd.
        const double tr = Rm(0, 0) + Rm(1, 1) + Rm(2, 2);
        if (tr > 0.0) {
          const double s = std::sqrt(tr + 1.0) * 2.0;
          q_ell[0] = 0.25 * s;
          q_ell[1] = (Rm(2, 1) - Rm(1, 2)) / s;
          q_ell[2] = (Rm(0, 2) - Rm(2, 0)) / s;
          q_ell[3] = (Rm(1, 0) - Rm(0, 1)) / s;
        }
        quat_normalize(q_ell, q_ell);
        set_pose(ell.pose, st.p, q_ell);
        const double s = config.covariance_sigma_scale;
        // SPHERE local axes: scale.x along body X of pose = first column of Rm
        // which is eigenvector of largest λ → use evals(0) for x after column map.
        ell.scale.x = 2.0 * s * std::sqrt(std::max(0.0, evals.at<double>(0)));
        ell.scale.y = 2.0 * s * std::sqrt(std::max(0.0, evals.at<double>(1)));
        ell.scale.z = 2.0 * s * std::sqrt(std::max(0.0, evals.at<double>(2)));
        ell.color = confirmed ? rgba(0.95f, 0.45f, 0.05f, 0.22f) :
          rgba(0.95f, 0.8f, 0.2f, 0.22f);
        arr.markers.push_back(ell);
      }
    }

    // Orientation uncertainty ellipses at axis tips (first-order, marginal).
    if (config.draw_orientation_uncertainty && cov_ok) {
      cv::Matx33d Ptt;
      for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
          Ptt(i, j) = cov.P_ros(i + 3, j + 3);
        }
      }
      const cv::Vec3d axes_dir[3] = {
        cv::Vec3d(ex[0], ex[1], ex[2]),
        cv::Vec3d(ey[0], ey[1], ey[2]),
        cv::Vec3d(ez[0], ez[1], ez[2]),
      };
      const std_msgs::msg::ColorRGBA axis_cols[3] = {
        rgba(1, 0, 0, 0.7f), rgba(0, 1, 0, 0.7f), rgba(0, 0, 1, 0.7f)};
      const double k = config.covariance_sigma_scale;
      const double amax = config.orientation_uncertainty_max_rad;
      for (int ai = 0; ai < 3; ++ai) {
        AxisDirectionalUncertainty du;
        if (!directional_axis_uncertainty(axes_dir[ai], Ptt, du) || !du.ok) {
          continue;
        }
        const double ang1 = std::min(amax, k * std::sqrt(du.lambda1));
        const double ang2 = std::min(amax, k * std::sqrt(du.lambda2));
        if (!(ang1 > 1e-6 || ang2 > 1e-6)) {
          continue;
        }
        const double tip_x = origin[0] + axis_len * axes_dir[ai][0];
        const double tip_y = origin[1] + axis_len * axes_dir[ai][1];
        const double tip_z = origin[2] + axis_len * axes_dir[ai][2];
        const double r1 = axis_len * std::tan(ang1);
        const double r2 = axis_len * std::tan(ang2);
        visualization_msgs::msg::Marker cone;
        cone.header = outline.header;
        cone.ns = "vmt_ori_unc";
        cone.id = base * 4 + ai;
        cone.type = visualization_msgs::msg::Marker::LINE_STRIP;
        cone.action = visualization_msgs::msg::Marker::ADD;
        cone.scale.x = 0.008;
        cone.color = axis_cols[ai];
        cone.pose.orientation.w = 1.0;
        constexpr int N = 24;
        for (int i = 0; i <= N; ++i) {
          const double th = 2.0 * M_PI * static_cast<double>(i) / N;
          const double cx = std::cos(th);
          const double sx = std::sin(th);
          const cv::Vec3d d =
            du.u1 * (r1 * cx) + du.u2 * (r2 * sx);
          cone.points.push_back(point3(tip_x + d[0], tip_y + d[1], tip_z + d[2]));
        }
        arr.markers.push_back(cone);
      }
    }
  }
  return arr;
}

}  // namespace vmt
