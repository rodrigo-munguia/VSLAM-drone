#include "camera_info_adapter.hpp"

#include "camera_distortion.hpp"
#include "quaternion_math.hpp"

#include <cmath>

namespace nam
{
namespace
{

bool nearly_equal(double a, double b, double eps)
{
  return std::fabs(a - b) <= eps;
}

bool supported_distortion_model(const std::string & model)
{
  return model.empty() || model == "plumb_bob";
}

}  // namespace

bool camera_models_intrinsics_equal(
  const CameraModelConfig & a,
  const CameraModelConfig & b,
  double eps)
{
  if (a.intrinsics.width != b.intrinsics.width ||
      a.intrinsics.height != b.intrinsics.height) {
    return false;
  }
  if (a.observation_domain != b.observation_domain) {
    return false;
  }
  if (a.optical_frame != b.optical_frame) {
    return false;
  }
  const auto & A = a.intrinsics;
  const auto & B = b.intrinsics;
  if (!nearly_equal(A.fx, B.fx, eps) || !nearly_equal(A.fy, B.fy, eps) ||
      !nearly_equal(A.cx, B.cx, eps) || !nearly_equal(A.cy, B.cy, eps)) {
    return false;
  }
  for (arma::uword i = 0; i < 5; ++i) {
    if (!nearly_equal(A.distortion_k(i), B.distortion_k(i), eps)) {
      return false;
    }
  }
  return true;
}

CameraInfoMapResult map_camera_info_to_model(
  const sensor_msgs::msg::CameraInfo & msg,
  CameraImageDomain domain,
  const CameraExtrinsics & payload_extrinsics,
  double min_depth_m,
  double unsupported_eps)
{
  CameraInfoMapResult out;
  if (msg.width < 1 || msg.height < 1) {
    out.error = "CameraInfo width/height must be >= 1";
    return out;
  }
  if ((msg.binning_x != 0 && msg.binning_x != 1) ||
      (msg.binning_y != 0 && msg.binning_y != 1)) {
    out.error = "unsupported binning_x/y (only 0 or 1 allowed)";
    return out;
  }
  const auto & roi = msg.roi;
  const bool roi_full =
    (roi.x_offset == 0 && roi.y_offset == 0) &&
    ((roi.width == 0 && roi.height == 0) ||
     (roi.width == msg.width && roi.height == msg.height));
  if (!roi_full) {
    out.error = "unsupported CameraInfo ROI (must be full-frame)";
    return out;
  }
  if (!supported_distortion_model(msg.distortion_model)) {
    out.error = "unsupported distortion_model='" + msg.distortion_model + "'";
    return out;
  }

  CameraModelConfig model;
  model.observation_domain = domain;
  model.optical_frame = msg.header.frame_id;
  model.extrinsics = payload_extrinsics;
  model.min_depth_m = min_depth_m;
  model.intrinsics.width = static_cast<int>(msg.width);
  model.intrinsics.height = static_cast<int>(msg.height);
  model.intrinsics.distortion_k.zeros();

  if (domain == CameraImageDomain::Raw) {
    if (msg.k.size() < 9) {
      out.error = "CameraInfo.K incomplete for raw path";
      return out;
    }
    const double fx = msg.k[0];
    const double fy = msg.k[4];
    const double cx = msg.k[2];
    const double cy = msg.k[5];
    const double skew = msg.k[1];
    if (!(std::isfinite(fx) && std::isfinite(fy) && std::isfinite(cx) &&
          std::isfinite(cy) && std::isfinite(skew)) ||
        !(fx > 0.0) || !(fy > 0.0)) {
      out.error = "invalid/uncalibrated K for raw path";
      return out;
    }
    if (!nearly_equal(skew, 0.0, unsupported_eps)) {
      out.error = "nonzero intrinsic skew is unsupported";
      return out;
    }
    // K structure: K[3]=0, K[6]=0, K[7]=0, K[8]=1
    if (!nearly_equal(msg.k[3], 0.0, unsupported_eps) ||
        !nearly_equal(msg.k[6], 0.0, unsupported_eps) ||
        !nearly_equal(msg.k[7], 0.0, unsupported_eps) ||
        !nearly_equal(msg.k[8], 1.0, unsupported_eps)) {
      out.error = "unsupported CameraInfo.K structure";
      return out;
    }
    model.intrinsics.fx = fx;
    model.intrinsics.fy = fy;
    model.intrinsics.cx = cx;
    model.intrinsics.cy = cy;

    std::vector<double> d = msg.d;
    if (d.size() > 5) {
      for (size_t i = 5; i < d.size(); ++i) {
        if (!nearly_equal(d[i], 0.0, unsupported_eps)) {
          out.error = "unsupported CameraInfo.D coefficients beyond k1..k3";
          return out;
        }
      }
    }
    while (d.size() < 5) {
      d.push_back(0.0);
    }
    // Empty D or length 2 or 5 are accepted; other lengths only if padded zeros.
    if (!(msg.d.empty() || msg.d.size() == 2 || msg.d.size() == 5 || msg.d.size() > 5)) {
      // length 1,3,4: pad with zeros already; OK if finite
    }
    for (size_t i = 0; i < 5; ++i) {
      if (!std::isfinite(d[i])) {
        out.error = "non-finite CameraInfo.D";
        return out;
      }
    }
    if (!nearly_equal(d[2], 0.0, unsupported_eps) ||
        !nearly_equal(d[3], 0.0, unsupported_eps) ||
        !nearly_equal(d[4], 0.0, unsupported_eps)) {
      out.error = "unsupported distortion: p1,p2,k3 must be ~0";
      return out;
    }
    model.intrinsics.distortion_k(0) = d[0];
    model.intrinsics.distortion_k(1) = d[1];
  } else {
    // Rectified: use P, force zero D. Reject nonzero Tx (stereo).
    if (msg.p.size() < 12) {
      out.error = "CameraInfo.P incomplete for rectified path";
      return out;
    }
    const double fx = msg.p[0];
    const double fy = msg.p[5];
    const double cx = msg.p[2];
    const double cy = msg.p[6];
    const double skew = msg.p[1];
    const double Tx = msg.p[3];
    const double Ty = msg.p[7];
    if (!(std::isfinite(fx) && std::isfinite(fy) && std::isfinite(cx) &&
          std::isfinite(cy) && std::isfinite(skew)) ||
        !(fx > 0.0) || !(fy > 0.0)) {
      out.error = "invalid P for rectified path";
      return out;
    }
    if (!nearly_equal(skew, 0.0, unsupported_eps)) {
      out.error = "nonzero rectified skew is unsupported";
      return out;
    }
    if (!nearly_equal(Tx, 0.0, unsupported_eps) ||
        !nearly_equal(Ty, 0.0, unsupported_eps)) {
      out.error = "nonzero stereo projection translation unsupported (monocular)";
      return out;
    }
    for (double v : msg.d) {
      if (!nearly_equal(v, 0.0, unsupported_eps)) {
        out.error = "rectified path requires D≈0";
        return out;
      }
    }
    // Non-identity R: reject in this slice (document limitation).
    if (msg.r.size() >= 9) {
      const double I[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
      for (size_t i = 0; i < 9; ++i) {
        if (!nearly_equal(msg.r[i], I[i], unsupported_eps)) {
          out.error = "nonidentity rectification rotation R unsupported in A3.1b";
          return out;
        }
      }
    }
    model.intrinsics.fx = fx;
    model.intrinsics.fy = fy;
    model.intrinsics.cx = cx;
    model.intrinsics.cy = cy;
  }

  if (!finalize_camera_model(model)) {
    out.error = "radial domain invalid for distortion coefficients";
    return out;
  }
  // Operational adapter: require full declared image coverage.
  if (!camera_model_covers_full_image(model)) {
    out.error = "calibration does not cover full image inverse domain";
    return out;
  }
  if (!validate_camera_model(model)) {
    out.error = "CameraModelConfig validation failed";
    return out;
  }
  out.model = model;
  out.ok = true;
  return out;
}

bool apply_camera_info_to_lifecycle(
  CalibrationLifecycle & life,
  const sensor_msgs::msg::CameraInfo & msg,
  CameraImageDomain domain,
  const CameraExtrinsics & payload_extrinsics,
  double min_depth_m)
{
  CameraInfoMapResult mapped =
    map_camera_info_to_model(msg, domain, payload_extrinsics, min_depth_m);
  if (!mapped.ok) {
    life.state = CalibrationLifecycleState::Invalid;
    ++life.invalid_count;
    return false;
  }
  if (life.state == CalibrationLifecycleState::Valid &&
      camera_models_intrinsics_equal(life.calibration, mapped.model)) {
    ++life.identical_repeat_count;
    mapped.identical_to_previous = true;
    return true;
  }
  mapped.model.generation = life.next_generation++;
  life.calibration = mapped.model;
  life.state = CalibrationLifecycleState::Valid;
  ++life.accepted_count;
  return true;
}

}  // namespace nam
