"""Deterministic tests for GT → public odom reference transform (FRAME-A2)."""
from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
import pytest

from vslam_replay.gt_reference_transform import (
    GtReferenceTransform,
    internal_robot_init_to_public,
    resolve_from_estimator_reference,
    resolve_paired_odom_fallback,
    resolve_reference_for_session,
    rotate_world_to_heading,
    transform_gt_trajectory,
    truth_enu_position_to_public_odom,
    truth_enu_position_to_public_odom_inverse,
    wrap_angle,
    yaw_from_quat,
    yaw_xy_align_diagnostic,
)
from vslam_replay.post_run_analysis import associate_timed, ate_metrics


def _ref_identity() -> GtReferenceTransform:
    ref = GtReferenceTransform(valid=True, method="test", yaw_enu=0.0)
    ref.robot_init_internal = (0.0, 0.0, 0.0)
    return ref


def test_identity_position_transform():
    ref = _ref_identity()
    x, y, z = ref.transform_position(3.0, 4.0, 5.0)
    assert (x, y, z) == pytest.approx((3.0, 4.0, 5.0))


def test_known_translation_only():
    ref = GtReferenceTransform(
        valid=True,
        yaw_enu=0.0,
        origin_x=1.0,
        origin_y=2.0,
        origin_z=3.0,
        robot_init_internal=(0.0, 0.0, 0.0),
    )
    x, y, z = ref.transform_position(4.0, 6.0, 8.0)
    assert (x, y, z) == pytest.approx((3.0, 4.0, 5.0))


def test_yaw_positive_and_negative_90():
    ref = GtReferenceTransform(
        valid=True,
        yaw_enu=math.pi / 2,
        origin_x=0.0,
        origin_y=0.0,
        origin_z=0.0,
        robot_init_internal=(0.0, 0.0, 0.0),
    )
    x, y, z = ref.transform_position(1.0, 0.0, 0.0)
    assert x == pytest.approx(0.0, abs=1e-9)
    assert y == pytest.approx(-1.0, abs=1e-9)
    ref.yaw_enu = -math.pi / 2
    x2, y2, z2 = ref.transform_position(0.0, 1.0, 0.0)
    assert x2 == pytest.approx(-1.0, abs=1e-9)
    assert y2 == pytest.approx(0.0, abs=1e-9)


def test_robot_init_public_D_axis():
    assert internal_robot_init_to_public(1.0, 2.0, 3.0) == (1.0, -2.0, -3.0)


def test_forward_inverse_roundtrip():
    kw = dict(
        yaw_enu=0.42,
        origin_x=10.0,
        origin_y=-3.0,
        origin_z=50.0,
        robot_init_internal=(0.1, -0.2, 0.05),
    )
    xg, yg, zg = 12.5, 4.0, 51.0
    xe, ye, ze = truth_enu_position_to_public_odom(xg, yg, zg, **kw)
    back = truth_enu_position_to_public_odom_inverse(xe, ye, ze, **kw)
    assert back == pytest.approx((xg, yg, zg))


def test_yaw_wraparound():
    assert wrap_angle(3.2) == pytest.approx(3.2 - 2 * math.pi)
    assert wrap_angle(-3.2) == pytest.approx(-3.2 + 2 * math.pi)


def test_reference_from_estimator_message():
    gt = np.array([[100.0, 1.0, 2.0, 10.0, 0, 0, 0, 1]])
    est = np.array([[100.0, 0.0, 0.0, 0.0, 0, 0, 0, 1]])
    ref_msg = {
        "valid": True,
        "heading_valid": True,
        "epoch_id": 7,
        "heading_stamp": {"sec": 100, "nanosec": 0},
        "yaw_enu_equivalent": 0.0,
        "altitude_update_enabled": False,
        "robot_init_x": 0.0,
        "robot_init_y": 0.0,
        "robot_init_z": 0.0,
    }
    ref = resolve_from_estimator_reference(ref_msg, gt, est, max_dt=0.01)
    assert ref.valid
    assert ref.origin_x == pytest.approx(1.0)
    assert ref.session_epoch_id == 7


def test_paired_fallback_missing_gt_fails():
    est = np.array([[1.0, 0, 0, 0, 0, 0, 0, 1]])
    gt = np.zeros((0, 8))
    ref = resolve_paired_odom_fallback(gt, est)
    assert not ref.valid


def test_synthetic_frame_offset_evaluation():
    """Known horizontal yaw offset: physical ref should recover low ATE; drift stays visible."""
    rng = np.random.default_rng(1)
    yaw_true = math.radians(30.0)
    c, s = math.cos(yaw_true), math.sin(yaw_true)
    pts = rng.normal(size=(80, 2)) * 2.0
    pts -= pts[0]
    t = np.linspace(0.0, 40.0, len(pts))
    gt = np.column_stack([t, pts[:, 0], pts[:, 1], np.zeros(len(pts))])
    quat_gt = [0, 0, math.sin(yaw_true / 2), math.cos(yaw_true / 2)]
    gt = np.hstack([gt, np.tile(quat_gt, (len(gt), 1))])
    # Estimator in its own frame: rotate GT by -yaw_true and add slow drift
    r_m = np.array([[c, s], [-s, c]])
    est_xy = (r_m @ pts.T).T
    est_xy += np.linspace(0, 0, len(pts))[:, None]  # zero drift baseline
    est_xy[-1, 0] += 0.5  # inject end drift in E only
    est = np.column_stack([t, est_xy, np.zeros(len(pts))])
    qe = [0, 0, 0, 1]
    est = np.hstack([est, np.tile(qe, (len(est), 1))])
    ref_msg = {
        "valid": True,
        "heading_valid": True,
        "epoch_id": 1,
        "heading_stamp": {"sec": int(t[0]), "nanosec": 0},
        "yaw_enu_equivalent": yaw_true,
        "altitude_update_enabled": False,
        "robot_init_x": 0.0,
        "robot_init_y": 0.0,
        "robot_init_z": 0.0,
    }
    ref = resolve_from_estimator_reference(ref_msg, gt, est, max_dt=0.5)
    aligned = transform_gt_trajectory(gt, ref)
    pe, pg, _ = associate_timed(est, aligned)
    m = ate_metrics(pe[:, 1:4], pg[:, 1:4])
    assert m["ate_rmse_xy"] < 0.15
    assert m["final_err_xy"] > 0.4


def test_diagnostic_se2_det_positive():
    est = np.random.default_rng(0).normal(size=(50, 3))
    gt = est + np.array([1.0, 2.0, 0.0])
    _, fit = yaw_xy_align_diagnostic(est, gt)
    assert fit["det"] > 0


def test_e3_offline_analyze_smoke():
    root = Path(__file__).resolve().parents[3]
    art = root / "docs/evidence/lslam_time_e3/artifacts"
    if not (art / "trajectories/localslam_odom.csv").exists():
        pytest.skip("TIME-E3 artifacts not present")
    from vslam_replay.post_run_analysis import analyze

    rep = analyze(art)
    raw = rep["ate_raw_cross_frame"]["ate_rmse_xy"]
    phy = rep["ate_physical_reference"]["ate_rmse_xy"]
    diag = rep["ate_diagnostic_se2"]["ate_rmse_xy"]
    assert raw > 100.0
    assert phy < raw
    assert diag < phy + 1.0  # diagnostic may absorb drift
    assert (art / "trajectories/ground_truth_reference.json").exists()


def test_json_roundtrip():
    ref = GtReferenceTransform(
        valid=True,
        method="estimator_reference_webots",
        yaw_enu=1.2,
        robot_init_internal=(1.0, 2.0, 3.0),
    )
    back = GtReferenceTransform.from_json(ref.to_json())
    assert back.yaw_enu == ref.yaw_enu
    assert back.robot_init_internal == ref.robot_init_internal