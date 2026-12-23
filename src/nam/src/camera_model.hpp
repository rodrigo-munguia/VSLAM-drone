#ifndef NAM_CAMERA_MODEL_HPP
#define NAM_CAMERA_MODEL_HPP

// Fixed intra-payload camera calibration + extrinsic (NAM-A2b.4).
//
// Frames:
//   A = payload AHRS FLU
//   C = camera optical (ROS: +X right, +Y down, +Z forward)
// Extrinsic T_AC maps camera coordinates into AHRS:
//   v_A = R_AC v_C + p_AC
// Quaternion storage: scalar-first Hamilton [qw,qx,qy,qz].
//
// Observation domain: native pixels. Supported distortion: Bouguet radial k1,k2
// (distortion_k[0], [1]). Tangential p1,p2 and k3 must be exactly zero.
// Zero skew. See camera_distortion.hpp (NAM-A3.1a.1).

#include "ahrs_compatibility.hpp"
#include "nam_types.hpp"
#include "quaternion_math.hpp"

#include <armadillo>
#include <cstdint>
#include <string>

namespace nam
{

enum class CameraImageDomain : std::uint8_t
{
  Raw = 0,
  Rectified = 1,
};

struct CameraIntrinsics
{
  int width = 0;
  int height = 0;
  double fx = 0.0;
  double fy = 0.0;
  double cx = 0.0;
  double cy = 0.0;
  // Bouguet: [k1, k2, p1, p2, k3]. Only k1,k2 used; p1,p2,k3 must be 0.
  arma::vec::fixed<5> distortion_k = arma::vec::fixed<5>(arma::fill::zeros);
};

struct CameraExtrinsics
{
  // Camera origin in AHRS coordinates [m].
  arma::vec::fixed<3> p_AC = arma::vec::fixed<3>(arma::fill::zeros);
  // Camera→AHRS rotation as scalar-first unit quaternion.
  arma::vec::fixed<4> q_AC = quat_identity();
};

// Axis-connected radial branch limits (NAM-A3.1a.1). Cached on finalized models.
struct RadialDomain
{
  double max_ideal_r2 = 0.0;
  double max_distorted_r = 0.0;
  bool valid = false;
};

struct CameraModelConfig
{
  CameraIntrinsics intrinsics;
  CameraExtrinsics extrinsics;
  // Minimum admissible camera-frame depth Z_C [m] for projection.
  double min_depth_m = 0.1;
  // Observation domain contract (raw distorted vs rectified/zero-D effective).
  CameraImageDomain observation_domain = CameraImageDomain::Raw;
  // Optical frame id from CameraInfo (empty for synthetic defaults).
  std::string optical_frame;
  // Monotonic calibration generation (0 = unset / synthetic default).
  std::uint64_t generation = 0;
  // Derived radial branch; set by finalize_camera_model / make_default_*.
  RadialDomain radial_domain;
};

// Validate finite positive geometry; allow finite k1,k2; reject nonzero p1,p2,k3.
// Requires radial_domain.valid (call finalize_camera_model first when building).
bool validate_camera_model(const CameraModelConfig & model);

// Compute/cache radial_domain from intrinsics. Returns false if branch invalid.
bool finalize_camera_model(
  CameraModelConfig & model,
  double conditioning_margin = 1e-3);

// True iff every image-corner distorted radius is reachable on the cached branch.
bool camera_model_covers_full_image(const CameraModelConfig & model);

// Default unified-payload assembly (slam-default) + 400×240 FOV 1.57 rad.
// Uses ahrs_compatibility::quaternion_from_ros_xyzw for extrinsic XYZW→WXYZ.
CameraModelConfig make_default_slam_payload_camera_model();

// Camera→AHRS rotation matrix R_AC (v_A = R_AC v_C).
bool camera_to_ahrs_rotation(
  const CameraExtrinsics & ext,
  arma::mat::fixed<3, 3> & R_AC);

}  // namespace nam

#endif  // NAM_CAMERA_MODEL_HPP
