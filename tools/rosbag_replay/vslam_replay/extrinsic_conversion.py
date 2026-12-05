"""ROS tf_static (FLU) → production Mono_cam_2_robot_* (internal body convention)."""
from __future__ import annotations

from typing import Dict, List, Tuple

import numpy as np

from vslam_replay.euler_r3 import euler_to_ra2b_col, ra2b_to_euler_col, rr2c_to_mono_euler_params

# A2 axis map (sensor_conversions.hpp, odometry_conversions.hpp).
D_FLU_TO_INTERNAL = np.diag([1.0, -1.0, -1.0])


def quat_xyzw_to_rot(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    """Child (camera_optical) → parent (base_link FLU): v_base_flu = R_tf @ v_cam."""
    return np.array(
        [
            [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
            [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
            [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)],
        ]
    )


def rot_flu_base_from_camera(
    translation_flu: Tuple[float, float, float],
    quat_xyzw: Tuple[float, float, float, float],
) -> Tuple[np.ndarray, np.ndarray]:
    r_tf = quat_xyzw_to_rot(*quat_xyzw)
    return r_tf, np.array(translation_flu, dtype=float)


def production_r_r2c_and_t_c2r(
    translation_flu: Tuple[float, float, float],
    quat_xyzw: Tuple[float, float, float, float],
) -> Tuple[np.ndarray, np.ndarray]:
    """
    Production EKF (`ekf_Jacobians.cpp`):

        pc = Rn2c * (p_N - r_N) - Rr2c * t_c2r
        Rr2c: robot → camera (ekf.hpp)
        t_c2r: camera origin in internal robot frame

    ROS records child→parent FLU: p_flu = R_tf @ p_cam + t_tf.

    Internal robot/body vectors use v_int = D @ v_flu (D = diag(1,-1,-1)).
    Camera optical frame is unchanged; rotation into internal robot is:

        R_robot_from_cam = D @ R_tf

    Therefore:

        Rr2c = (D @ R_tf).T = R_tf.T @ D

    Camera lever arm in internal robot:

        t_c2r = D @ t_tf

    Attitude IMU boundary still uses ros_rpy_to_internal separately.
    """
    r_tf, t_flu = rot_flu_base_from_camera(translation_flu, quat_xyzw)
    r_robot_from_cam = D_FLU_TO_INTERNAL @ r_tf
    rr2c = r_robot_from_cam.T
    tc2r = D_FLU_TO_INTERNAL @ t_flu
    return rr2c, tc2r


def mono_cam_params_from_tf(
    translation_flu: Tuple[float, float, float],
    quat_xyzw: Tuple[float, float, float, float],
) -> Dict[str, float]:
    rr2c, tc2r = production_r_r2c_and_t_c2r(translation_flu, quat_xyzw)
    roll, pitch, yaw = rr2c_to_mono_euler_params(rr2c)
    return {
        "Mono_cam_2_robot_axis_x": float(roll),
        "Mono_cam_2_robot_axis_y": float(pitch),
        "Mono_cam_2_robot_axis_z": float(yaw),
        "Mono_cam_2_robot_pos_x": float(tc2r[0]),
        "Mono_cam_2_robot_pos_y": float(tc2r[1]),
        "Mono_cam_2_robot_pos_z": float(tc2r[2]),
    }


def euler_params_to_rr2c(params: Dict[str, float]) -> np.ndarray:
    return euler_to_ra2b_col(
        params["Mono_cam_2_robot_axis_x"],
        params["Mono_cam_2_robot_axis_y"],
        params["Mono_cam_2_robot_axis_z"],
    )


def euler_params_to_tc2r(params: Dict[str, float]) -> np.ndarray:
    return np.array(
        [
            params["Mono_cam_2_robot_pos_x"],
            params["Mono_cam_2_robot_pos_y"],
            params["Mono_cam_2_robot_pos_z"],
        ]
    )


def rn2r_from_euler(phi: float, theta: float, psi: float) -> np.ndarray:
    return euler_to_ra2b_col(phi, theta, psi)


def pinhole_project(pc: np.ndarray, fc_u: float, fc_v: float, cc_u: float, cc_v: float) -> Tuple[float, float]:
    """Raw pinhole (mono8 / k=0); matches projection when distortion is zero."""
    if pc[2] <= 0.0:
        raise ValueError("camera depth must be positive")
    u = fc_u * pc[0] / pc[2] + cc_u
    v = fc_v * pc[1] / pc[2] + cc_v
    return float(u), float(v)


def camera_point_from_nav(
    params: Dict[str, float],
    p_nav: np.ndarray,
    r_nav: np.ndarray,
    phi: float = 0.0,
    theta: float = 0.0,
    psi: float = 0.0,
) -> np.ndarray:
    """p_camera = Rr2c * (p_N - r_N) - Rr2c * t_c2r with Rn2r = I when attitude zero."""
    return project_nav_point(params, p_nav, r_nav, phi, theta, psi)


def project_nav_point(
    params: Dict[str, float],
    p_nav: np.ndarray,
    r_nav: np.ndarray,
    phi: float = 0.0,
    theta: float = 0.0,
    psi: float = 0.0,
) -> np.ndarray:
    """pc = Rn2c * (p_N - r_N) - Rr2c * t_c2r (level/ general attitude)."""
    rr2c = euler_params_to_rr2c(params)
    tc2r = euler_params_to_tc2r(params)
    rn2r = rn2r_from_euler(phi, theta, psi)
    rn2c = rr2c @ rn2r
    pnr = p_nav - r_nav
    return rn2c @ pnr - rr2c @ tc2r


def landmark_from_center_ray(
    params: Dict[str, float],
    depth_m: float,
    r_nav: np.ndarray,
    phi: float = 0.0,
    theta: float = 0.0,
    psi: float = 0.0,
    uvd: Tuple[float, float] | None = None,
    principal: Tuple[float, float] = (240.0, 135.0),
) -> np.ndarray:
    """Mirror `landmark_at_depth` / `Jac_e_init_feat_func` center-ray geometry (hc ∥ +Z_cam)."""
    rr2c = euler_params_to_rr2c(params)
    tc2r = euler_params_to_tc2r(params)
    rn2r = rn2r_from_euler(phi, theta, psi)
    rr2n = rn2r.T
    rc2r = rr2c.T
    rc2n = rr2n @ rc2r
    hc = np.array([0.0, 0.0, 1.0])
    hn = rc2n @ hc
    m = hn / np.linalg.norm(hn)
    t_c_nav = r_nav + rr2n @ tc2r
    return t_c_nav + depth_m * m


def internal_nav_to_public_odom(p_int: np.ndarray) -> np.ndarray:
    return D_FLU_TO_INTERNAL @ p_int


def physical_ground_below_robot_m(vertical_m: float) -> np.ndarray:
    """
    Ground `vertical_m` below robot body origin in ROS public odom (+Z up).

    internal z_pub = D_z * z_int => z_int = -z_pub when x,y unchanged.
    """
    z_pub = -vertical_m
    z_int = -z_pub
    return np.array([0.0, 0.0, z_int])


def verify_mono_cam_params(params: Dict[str, float], atol: float = 1e-6) -> List[str]:
    errors: List[str] = []
    rr2c = euler_params_to_rr2c(params)
    if not np.allclose(rr2c @ rr2c.T, np.eye(3), atol=atol):
        errors.append("Rr2c is not orthogonal")
    if abs(float(np.linalg.det(rr2c)) - 1.0) > 1e-5:
        errors.append("Rr2c determinant != 1")
    tc2r = euler_params_to_tc2r(params)
    p_robot = np.zeros(3)
    p_cam = rr2c @ (p_robot - tc2r)
    if not np.allclose(p_robot, rr2c.T @ p_cam + tc2r, atol=1e-9):
        errors.append("forward/inverse lever inconsistent")
    return errors


def optical_axis_internal_robot(params: Dict[str, float]) -> Tuple[float, float, float]:
    """Direction of camera +Z optical axis in internal robot frame."""
    rr2c = euler_params_to_rr2c(params)
    d = rr2c.T @ np.array([0.0, 0.0, 1.0])
    return float(d[0]), float(d[1]), float(d[2])


def params_match_tf_manifest(
    manifest_ext: Dict[str, float],
    translation_flu: Tuple[float, float, float],
    quat_xyzw: Tuple[float, float, float, float],
    atol: float = 1e-4,
) -> List[str]:
    expected = mono_cam_params_from_tf(translation_flu, quat_xyzw)
    issues: List[str] = []
    for k, v in expected.items():
        if k not in manifest_ext:
            issues.append(f"manifest missing {k}")
            continue
        if abs(float(manifest_ext[k]) - float(v)) > atol:
            issues.append(f"{k}: manifest={manifest_ext[k]} expected={v}")
    return issues


def legacy_b1c_rr2c_and_params(
    translation_flu: Tuple[float, float, float],
    quat_xyzw: Tuple[float, float, float, float],
) -> Dict[str, float]:
    """Incorrect B1c rotation-only-FLU mapping (retained for regression comparison)."""
    r_tf, _ = rot_flu_base_from_camera(translation_flu, quat_xyzw)
    tc2r = D_FLU_TO_INTERNAL @ np.array(translation_flu, dtype=float)
    roll, pitch, yaw = ra2b_to_euler_col(r_tf)
    return {
        "Mono_cam_2_robot_axis_x": float(roll),
        "Mono_cam_2_robot_axis_y": float(pitch),
        "Mono_cam_2_robot_axis_z": float(yaw),
        "Mono_cam_2_robot_pos_x": float(tc2r[0]),
        "Mono_cam_2_robot_pos_y": float(tc2r[1]),
        "Mono_cam_2_robot_pos_z": float(tc2r[2]),
    }