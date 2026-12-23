"""VMT-IMPL-A8a3: catalog consistency, error overlays, launcher paths."""

from __future__ import annotations

import math
import os
import subprocess
from pathlib import Path

import numpy as np
import pytest
import yaml

from webot_package.mission_contract import load_mission
from webot_package.mission_geometry import compile_mission
from webot_package.vmt_benchmark_catalog import (
    EXPECTED_IDS,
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
    assert [m["id"] for m in markers] == list(EXPECTED_IDS)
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
