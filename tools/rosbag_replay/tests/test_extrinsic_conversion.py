"""Physical extrinsic regression (B1c.1) — mirrors production projection / init geometry."""
from __future__ import annotations

import math

import numpy as np
import pytest

from vslam_replay.euler_r3 import euler_to_ra2b_col, rr2c_to_mono_euler_params
from vslam_replay.extrinsic_conversion import (
    D_FLU_TO_INTERNAL,
    euler_params_to_rr2c,
    internal_nav_to_public_odom,
    landmark_from_center_ray,
    legacy_b1c_rr2c_and_params,
    mono_cam_params_from_tf,
    camera_point_from_nav,
    optical_axis_internal_robot,
    pinhole_project,
    physical_ground_below_robot_m,
    production_r_r2c_and_t_c2r,
    project_nav_point,
    quat_xyzw_to_rot,
    verify_mono_cam_params,
)

UAV_Q = (0.7071067811865475, 0.7071067811865476, 0.0, 0.0)
UAV_T = (0.0, 0.0, -0.048)


@pytest.fixture
def uav_params():
    return mono_cam_params_from_tf(UAV_T, UAV_Q)


@pytest.fixture
def legacy_params():
    return legacy_b1c_rr2c_and_params(UAV_T, UAV_Q)


def test_a_camera_mounting(uav_params):
    assert verify_mono_cam_params(uav_params) == []
    ax = optical_axis_internal_robot(uav_params)
    assert ax[2] > 0.9  # internal +Z is physical down
    assert uav_params["Mono_cam_2_robot_pos_z"] == pytest.approx(0.048)


def test_b_ground_projection(uav_params, legacy_params):
    r_nav = np.zeros(3)
    p_gnd = physical_ground_below_robot_m(3.0)
    pc = project_nav_point(uav_params, p_gnd, r_nav)
    assert pc[2] == pytest.approx(2.952, rel=0, abs=1e-3)
    assert abs(pc[0]) < 1e-6 and abs(pc[1]) < 1e-6
    pc_bad = project_nav_point(legacy_params, p_gnd, r_nav)
    assert pc_bad[2] < 0.0


def test_c_center_ray_landmark(uav_params, legacy_params):
    depth = 2.952
    lm = landmark_from_center_ray(uav_params, depth, np.zeros(3))
    pub = internal_nav_to_public_odom(lm)
    assert lm[2] == pytest.approx(3.0, abs=1e-3)
    assert pub[2] == pytest.approx(-3.0, abs=1e-3)
    lm_bad = landmark_from_center_ray(legacy_params, depth, np.zeros(3))
    assert lm_bad[2] < 0.0


def test_matrix_exact_euler_negative_half_pi(uav_params):
    rr2c_target = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]], dtype=float)
    rr2c_yaml = euler_params_to_rr2c(uav_params)
    assert np.max(np.abs(rr2c_yaml - rr2c_target)) < 1e-9
    assert uav_params["Mono_cam_2_robot_axis_z"] == pytest.approx(-math.pi / 2)
    wrong = euler_to_ra2b_col(0, 0, math.pi / 2)
    assert np.max(np.abs(wrong - rr2c_target)) > 1.0


def test_d_off_axis_exact_camera_and_pixels(uav_params):
    r_nav = np.zeros(3)
    fc = fy = 341.27
    cx, cy = 240.0, 135.0
    cases = [
        (np.array([1.0, 0.0, 3.0]), np.array([0.0, 1.0, 2.952]), (240.0, 250.60636856368563)),
        (np.array([0.0, 1.0, 3.0]), np.array([-1.0, 0.0, 2.952]), (124.39363143631437, 135.0)),
    ]
    for p_int, pc_exp, uv_exp in cases:
        pc = camera_point_from_nav(uav_params, p_int, r_nav)
        assert np.allclose(pc, pc_exp, atol=1e-9)
        u, v = pinhole_project(pc, fc, fy, cx, cy)
        assert u == pytest.approx(uv_exp[0], abs=1e-6)
        assert v == pytest.approx(uv_exp[1], abs=1e-6)
    wrong = dict(uav_params)
    wrong["Mono_cam_2_robot_axis_z"] = math.pi / 2
    pc_bad = camera_point_from_nav(wrong, cases[0][0], r_nav)
    assert not np.allclose(pc_bad, cases[0][1], atol=0.1)


def test_e_non_level_attitude(uav_params):
    p_gnd = physical_ground_below_robot_m(3.0)
    pc = project_nav_point(uav_params, p_gnd, np.zeros(3), phi=0.1, theta=-0.05, psi=0.2)
    assert pc[2] > 0.0


def test_f_rr2c_matches_closed_form(uav_params):
    rr2c, tc2r = production_r_r2c_and_t_c2r(UAV_T, UAV_Q)
    r_tf = quat_xyzw_to_rot(*UAV_Q)
    assert np.allclose(rr2c, (D_FLU_TO_INTERNAL @ r_tf).T, atol=1e-9)
    assert np.allclose(tc2r, D_FLU_TO_INTERNAL @ np.array(UAV_T), atol=1e-9)
    r, p, y = rr2c_to_mono_euler_params(rr2c)
    assert np.max(np.abs(euler_to_ra2b_col(r, p, y) - rr2c)) < 1e-9
    assert np.max(np.abs(euler_params_to_rr2c(uav_params) - rr2c)) < 1e-9


def test_legacy_not_equivalent_to_corrected(legacy_params, uav_params):
    assert not np.allclose(
        euler_params_to_rr2c(legacy_params),
        euler_params_to_rr2c(uav_params),
        atol=1e-6,
    )