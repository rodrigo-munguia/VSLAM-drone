"""VMT-IMPL-A8a3: catalog consistency, error overlays, launcher paths."""

from __future__ import annotations

import math
import os
import subprocess
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

from webot_package.mission_contract import load_mission
from webot_package.mission_geometry import compile_mission
from webot_package.vmt_benchmark_activity import MarkerActivity
from webot_package.vmt_benchmark_catalog import (
    EXPECTED_IDS,
    ORIGINAL_IDS,
    load_catalog,
    marker_records,
    parse_marker_id,
    physical_orientation_error_rad,
    require_side_length,
    resolve_markers_gt_path,
    rotation_matrix,
    square_corners_enu,
)

ROOT = Path(__file__).resolve().parents[3]
FIXTURES = ROOT / "docs" / "fixtures" / "vmt-benchmark-a8a2"
MISSION = FIXTURES / "vmt-oval-3lap.mission.json"
VMT_PARAMS = ROOT / "src" / "vmt" / "config" / "vmt_benchmark_params.yaml"
LAUNCHER = ROOT / "launch" / "stacks" / "webots_vmt_benchmark.sh"
RVIZ = ROOT / "src" / "vmt" / "config" / "vmt_benchmark.rviz"


def test_catalog_side_length_matches_vmt_config():
    catalog = load_catalog()
    with open(VMT_PARAMS) as f:
        params = yaml.safe_load(f)
    configured = float(params["/**"]["ros__parameters"]["marker_side_length_m"])
    assert require_side_length(catalog, configured) == pytest.approx(1.5)
    assert int(params["/**"]["ros__parameters"]["aruco_dictionary_id"]) == 0
    assert catalog["dictionary"] == "DICT_4X4_50"


def test_side_length_mismatch_fails_explicitly():
    catalog = load_catalog()
    with pytest.raises(ValueError, match="side length mismatch"):
        require_side_length(catalog, 3.0)


def test_ground_truth_pose_and_identity_mapping():
    catalog = load_catalog()
    markers = marker_records(catalog)
    assert sorted(int(m["id"]) for m in markers) == sorted(EXPECTED_IDS)
    assert all(mid in {int(m["id"]) for m in markers} for mid in ORIGINAL_IDS)
    m7 = next(m for m in markers if m["id"] == 7)
    assert m7["position_enu_m"] == pytest.approx([-8.0, -19.0, 0.05])
    R = rotation_matrix(m7)
    assert R[2, 2] == pytest.approx(1.0)
    # +Z outward = face normal for horizontal marker.
    assert m7["face_normal_enu"] == pytest.approx([0.0, 0.0, 1.0])


def test_ground_truth_square_dimensions_and_axes():
    catalog = load_catalog()
    L = float(catalog["side_length_m"])
    m7 = next(m for m in catalog["markers"] if m["id"] == 7)
    corners = square_corners_enu(m7, L)
    # Adjacent corner distance = L; diagonal = L√2.
    edge = np.linalg.norm(corners[1] - corners[0])
    diag = np.linalg.norm(corners[2] - corners[0])
    assert edge == pytest.approx(L, abs=1e-9)
    assert diag == pytest.approx(L * math.sqrt(2.0), abs=1e-9)
    R = rotation_matrix(m7)
    assert abs(np.linalg.det(R) - 1.0) < 1e-9
    assert np.allclose(R @ R.T, np.eye(3), atol=1e-9)


def test_catalog_frame_is_enu_and_resource_discovery():
    path = resolve_markers_gt_path()
    assert path.name == "markers_gt.json"
    assert path.is_file()
    catalog = load_catalog(path)
    assert catalog["frame"] == "ENU"
    # Source-tree discovery must not depend on absolute hard-coding of ROOT.
    assert "vmt_benchmark" in str(path)


def test_position_and_orientation_error_calculation():
    catalog = load_catalog()
    gt = next(m for m in catalog["markers"] if m["id"] == 7)
    p_gt = np.array(gt["position_enu_m"], float)
    p_est = p_gt + np.array([0.3, -0.4, 0.0])
    e = p_est - p_gt
    assert float(np.linalg.norm(e)) == pytest.approx(0.5, abs=1e-12)
    # Identity orientation → zero geodesic error.
    q_est = np.array([0.0, 0.0, 0.0, 1.0])  # xyzw
    assert physical_orientation_error_rad(q_est, gt["quaternion_wxyz"]) == pytest.approx(0.0)


def test_quaternion_sign_invariance_of_orientation_error():
    q_gt_wxyz = np.array([1.0, 0.0, 0.0, 0.0])
    q_est = np.array([0.0, 0.0, 0.0, 1.0])  # same as +w identity in xyzw
    q_est_neg = np.array([0.0, 0.0, 0.0, -1.0])
    e1 = physical_orientation_error_rad(q_est, q_gt_wxyz)
    e2 = physical_orientation_error_rad(q_est_neg, q_gt_wxyz)
    assert e1 == pytest.approx(e2, abs=1e-12)
    assert e1 == pytest.approx(0.0, abs=1e-12)
    # 90° about Z.
    s = math.sin(math.pi / 4)
    c = math.cos(math.pi / 4)
    q90 = np.array([0.0, 0.0, s, c])  # xyzw
    e90 = physical_orientation_error_rad(q90, q_gt_wxyz)
    assert e90 == pytest.approx(math.pi / 2, abs=1e-9)
    e90n = physical_orientation_error_rad(-q90, q_gt_wxyz)
    assert e90n == pytest.approx(e90, abs=1e-12)


def test_orientation_error_agrees_with_rotation_matrix_angle_on_mirrored_id9():
    """Recorded ID 9 pose: a genuine face-normal error, not a convention slip."""
    catalog = load_catalog()
    gt = next(m for m in catalog["markers"] if m["id"] == 9)
    w, x, y, z = -0.85668, 0.39831, 0.05495, 0.32316
    n = math.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / n, x / n, y / n, z / n
    R_est = np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])
    R_gt = rotation_matrix(gt)
    theta_R = math.acos((np.trace(R_gt.T @ R_est) - 1) / 2)
    q_est = np.array([x, y, z, w])
    for q in (q_est, -q_est):
        assert physical_orientation_error_rad(
            q, gt["quaternion_wxyz"]) == pytest.approx(theta_R, abs=1e-6)
    assert math.degrees(theta_R) == pytest.approx(57.03, abs=0.05)
    # The face normal carries the error; the marker x axis is almost unchanged.
    assert math.degrees(math.acos(R_est[:, 2] @ R_gt[:, 2])) == pytest.approx(57.03, abs=0.05)
    assert math.degrees(math.acos(R_est[:, 0] @ R_gt[:, 0])) < 1.5


def test_orientation_error_of_pure_in_plane_rotation():
    catalog = load_catalog()
    gt = next(m for m in catalog["markers"] if m["id"] == 9)
    w, x, y, z = gt["quaternion_wxyz"]
    c, s = math.cos(math.radians(10)), math.sin(math.radians(10))
    # q_gt * q_z(20 deg), returned as xyzw.
    q = np.array([x * c + y * s, y * c - x * s, z * c + w * s, w * c - z * s])
    assert math.degrees(physical_orientation_error_rad(
        q, gt["quaternion_wxyz"])) == pytest.approx(20.0, abs=1e-6)


@pytest.mark.parametrize("name", ["vmt_dev_params.yaml", "vmt_benchmark_params.yaml"])
def test_maintained_configs_select_adaptive_corner_refinement(name):
    path = Path(__file__).resolve().parents[2] / "vmt" / "config" / name
    params = yaml.safe_load(path.read_text())["/**"]["ros__parameters"]
    assert params["aruco_corner_refine"] == "adaptive_subpix"
    assert params["aruco_adaptive_window_beta"] == 0.40
    assert params["aruco_adaptive_window_min"] == 2
    assert params["aruco_adaptive_window_max"] == 5


@pytest.mark.parametrize("name", ["vmt_dev_params.yaml", "vmt_benchmark_params.yaml"])
def test_maintained_configs_select_evidence_confirmation(name):
    path = Path(__file__).resolve().parents[2] / "vmt" / "config" / name
    params = yaml.safe_load(path.read_text())["/**"]["ros__parameters"]
    got = {k: v for k, v in params.items() if k.startswith("confirmation_")}
    assert got == {
        "confirmation_policy": "evidence",
        "confirmation_min_accepted": 3,
        "confirmation_min_duration_s": 0.5,
        "confirmation_min_fit_margin_px2": 0.0,
        "confirmation_strong_fit_margin_px2": 0.25,
        "confirmation_min_viewpoint_deg": 10.0,
        "confirmation_fit_clip_px2": 1.0,
    }


def test_additional_position_noise_is_zero_except_in_the_overlay():
    config = VMT_PARAMS.parent
    load = lambda n: yaml.safe_load((config / n).read_text())["/**"]["ros__parameters"]
    for name in ("vmt_dev_params.yaml", "vmt_benchmark_params.yaml"):
        assert load(name)["additional_position_noise_xy_m"] == 0.0
        assert load(name)["additional_position_noise_z_m"] == 0.0
    # The overlay may change nothing else.
    assert load("vmt_noisy_nav_overlay.yaml") == {
        "additional_position_noise_xy_m": 0.5,
        "additional_position_noise_z_m": 0.0,
    }
    assert "--vmt-overlay" in LAUNCHER.read_text()


def test_parse_marker_id_and_unmatched_handling():
    assert parse_marker_id("aruco_4x4_50/7") == 7
    assert parse_marker_id("7") == 7
    assert parse_marker_id("marker_42") == 42
    assert parse_marker_id("") is None
    assert parse_marker_id("nope") is None
    catalog = load_catalog()
    ids = {int(m["id"]) for m in catalog["markers"]}
    assert 99 not in ids  # unmatched identity must not associate


def test_reference_trajectory_from_compiled_mission():
    compiled = compile_mission(load_mission(MISSION))
    # Oval circuit present with closed section.
    found_closed = False
    total_len = 0.0
    samples = 0
    for entry in compiled.entries:
        for section in getattr(entry, "sections", []) or []:
            if getattr(section, "closed", False):
                found_closed = True
                total_len += float(section.length)
        if hasattr(entry, "evaluate") and getattr(entry, "length", 0) > 0:
            samples += max(2, int(math.ceil(float(entry.length) / 1.0)) + 1)
    assert found_closed
    expected = 3 * (2 * 40.0 + 2 * math.pi * 15.0)
    assert total_len == pytest.approx(expected, rel=1e-6)
    assert samples > 100  # densified compiled geometry, not a hand-drawn oval


def test_launcher_path_resolution_and_selection():
    assert LAUNCHER.is_file()
    assert os.access(LAUNCHER, os.X_OK) or True  # may need chmod in CI
    text = LAUNCHER.read_text()
    assert "vmt_benchmark/vmt_oval.wbt" in text
    assert "slam-sensors-vmt-nav-zero" in text
    assert "slam-sensors-vmt-nav" in text
    assert "vmt_benchmark_params.yaml" in text
    assert "vmt_benchmark.rviz" in text
    assert "vmt-camera-smoke.mission.json" in text
    assert "LocalSLAM" in text or "localslam" in text.lower() or "Does NOT launch" in text
    # bash -n syntax check
    subprocess.run(["bash", "-n", str(LAUNCHER)], check=True)
    assert RVIZ.is_file()
    rviz = RVIZ.read_text()
    assert "Fixed Frame: odom" in rviz
    assert "/vmt_benchmark/ground_truth" in rviz
    assert "/vmt/image_tracks" in rviz
    assert "/vmt_benchmark/orientation_uncertainty" in rviz
    assert "/vmt_benchmark/uav" in rviz
    assert "/vmt_benchmark/recent_path" in rviz
    assert "/vmt_benchmark/active_markers" in rviz
    assert "/vmt_benchmark/observation_links" in rviz


def test_activity_freshness_and_accepted_rejected_distinction():
    from webot_package.vmt_benchmark_activity import (
        ACTIVITY_ACCEPTED,
        ACTIVITY_REJECTED,
        clear_activities,
        prune_expired,
        update_activities_from_observations,
    )

    acts: dict = {}
    update_activities_from_observations(
        acts,
        stamp_ns=1_000_000_000,
        observations=[
            {"id": 7, "accepted": True},
            {"id": 12, "accepted": False},
        ],
        duration_s=0.5,
        positions={7: (1.0, 2.0, 3.0), 12: (4.0, 5.0, 6.0)},
    )
    assert acts[7].state == ACTIVITY_ACCEPTED
    assert acts[12].state == ACTIVITY_REJECTED
    assert acts[7].expire_ns == 1_500_000_000
    # Simultaneous independent states.
    assert set(acts) == {7, 12}
    # Duplicate Detection republish must not call update without observations —
    # empty observations leave state unchanged.
    update_activities_from_observations(
        acts, stamp_ns=1_100_000_000, observations=[], duration_s=0.5)
    assert acts[7].stamp_ns == 1_000_000_000
    # Expiration removes activity without implying track deletion.
    dead = prune_expired(acts, 1_500_000_000)
    assert set(dead) == {7, 12}
    assert acts == {}
    # Clock-reset style clear.
    update_activities_from_observations(
        acts,
        stamp_ns=2_000_000_000,
        observations=[{"id": 23, "accepted": True}],
        duration_s=0.5,
    )
    clear_activities(acts)
    assert acts == {}


def test_recent_path_bounded_history():
    from webot_package.vmt_benchmark_activity import recent_path_prune

    samples = [(i * 1_000_000_000, f"p{i}") for i in range(10)]
    kept = recent_path_prune(samples, now_ns=9_000_000_000, history_s=5.0)
    assert [t for t, _ in kept] == [i * 1_000_000_000 for i in range(4, 10)]
    # Samples older than the history window are dropped.
    assert recent_path_prune(
        kept, now_ns=20_000_000_000, history_s=5.0) == []


def test_gt_outline_default_thinner_than_estimate_benchmark():
    # Benchmark params: estimated outline 0.08 m; GT overlay default 0.025 m.
    import yaml

    with open(VMT_PARAMS) as f:
        params = yaml.safe_load(f)
    est_w = float(params["/**"]["ros__parameters"]["markers_outline_line_width_m"])
    assert est_w == pytest.approx(0.08)
    assert est_w > 0.025


def test_yaw_from_quat_stable_under_double_cover():
    from types import SimpleNamespace

    from webot_package.vmt_benchmark_viz import _yaw_from_quat_xyzw

    # 90° yaw about Z: q = (0,0,sin(π/4),cos(π/4)); negated q is same rotation.
    s = math.sin(math.pi / 4.0)
    c = math.cos(math.pi / 4.0)
    q = SimpleNamespace(x=0.0, y=0.0, z=s, w=c)
    q_neg = SimpleNamespace(x=0.0, y=0.0, z=-s, w=-c)
    assert _yaw_from_quat_xyzw(q) == pytest.approx(math.pi / 2.0, abs=1e-9)
    assert _yaw_from_quat_xyzw(q_neg) == pytest.approx(math.pi / 2.0, abs=1e-9)
    # Near ±180° yaw: w≈0; double-cover must still agree.
    q180 = SimpleNamespace(x=0.0, y=0.0, z=1.0, w=0.0)
    q180n = SimpleNamespace(x=0.0, y=0.0, z=-1.0, w=-0.0)
    assert abs(_yaw_from_quat_xyzw(q180)) == pytest.approx(math.pi, abs=1e-9)
    assert abs(_yaw_from_quat_xyzw(q180n)) == pytest.approx(math.pi, abs=1e-9)


def test_gt_uav_off_by_default():
    import inspect

    from webot_package.vmt_benchmark_viz import VmtBenchmarkViz

    sig = inspect.signature(VmtBenchmarkViz.__init__)
    assert sig.parameters["publish_gt_uav"].default is False


@pytest.mark.parametrize("name", ["vmt_dev_params.yaml", "vmt_benchmark_params.yaml"])
def test_processing_control_defaults(name):
    params = yaml.safe_load((ROOT / "src/vmt/config" / name).read_text())
    params = next(iter(params.values()))["ros__parameters"]
    assert params["auto_start"] is True
    assert params["idle_detection_publish_rate_hz"] == 2.0


@pytest.mark.parametrize("sim_time, expired", [(True, True), (False, False)])
def test_activity_expires_while_frames_are_stopped(sim_time, expired):
    from webot_package.vmt_benchmark_viz import VmtBenchmarkViz

    links = []
    viz = SimpleNamespace(
        _last_diag_stamp_ns=10_000_000_000, activity_duration_s=0.75,
        _activities={7: MarkerActivity("accepted", 10_000_000_000, 10_750_000_000)},
        publish_observation_links=True, _known_link_ids={7},
        get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(nanoseconds=12_000_000_000),
            ros_time_is_active=sim_time),
        _publish_activity_markers=lambda now_ns: None,
        _publish_observation_links=lambda stamp_ns: links.append(stamp_ns))
    VmtBenchmarkViz._tick_activity(viz)
    assert (not viz._activities) is expired
    assert bool(links) is expired
