"""VMT-IMPL-A8a1: dedicated benchmark world, markers, and registration tests."""

from __future__ import annotations

import json
import math
import re
import subprocess
import sys
from pathlib import Path

import cv2
import cv2.aruco as aruco
import numpy as np
import pytest

from webot_package import multirotor_site

PROJECT = Path(__file__).resolve().parents[1]
WORLD_DIR = PROJECT / "worlds" / "vmt_benchmark"
BUILD_SCRIPT = WORLD_DIR / "build_vmt_oval_world.py"
WORLD = WORLD_DIR / "vmt_oval.wbt"
CATALOG = WORLD_DIR / "markers_gt.json"
PROTO_SRC = PROJECT / "protos" / "ArucoMarker.proto"
PROTO_WORLD = WORLD_DIR / "ArucoMarker.proto"
from webot_package.vmt_benchmark_catalog import EXPECTED_IDS
from webot_package.vmt_benchmark_catalog import ORIGINAL_IDS

# Frozen A8b2 poses for the original six (must not change in A8b3+).
ORIGINAL_POSES_ENU = {
    7: [-8.0, -19.0, 0.05],
    12: [12.0, -10.0, 0.5],
    18: [40.2, -5.6, 1.0],
    23: [16.0, 10.5, 2.0],
    31: [-12.0, 20.5, 1.5],
    42: [-28.3, 3.7, 0.8],
}


@pytest.fixture(scope="module")
def catalog():
    return json.loads(CATALOG.read_text())


def test_registration_resolves_and_validates():
    path, site = multirotor_site.resolve_site("vmt_benchmark/vmt_oval.wbt")
    assert path == WORLD.resolve()
    assert site.registration == "vmt-benchmark"
    assert site.world == "vmt_benchmark/vmt_oval.wbt"
    assert site.axes == "ENU" and site.altitude == "world_up" and site.step_ms == 8
    assert site.cruise_z_m == (10.0, 20.0)
    assert site.pad_surface_z_m == 0.0
    assert site.touchdown_z_m == pytest.approx(0.07, abs=0.002)
    assert site.spawn_m == (0.0, 0.0, 0.2)
    assert site.footprint_m == (-80.0, -80.0, 80.0, 80.0)
    assert site.margin_m >= 25
    assert site.contains((0, 0))
    # Future oval path samples stay inside tracking margin.
    assert site.contains((-20, -15)) and site.contains((35, 0))
    assert multirotor_site.resolve_site(str(path)) == (path, site)


def test_earth_and_zaca_unchanged():
    earth_path, earth = multirotor_site.resolve_site("earth_aerial.wbt")
    zaca_path, zaca = multirotor_site.resolve_site("zaca/zaca_aerial.wbt")
    assert earth.registration == "earth-aerial"
    assert earth.cruise_z_m == (35.0, 75.0)
    assert zaca.registration == "zaca-entrance"
    assert zaca.cruise_z_m == (35.0, 75.0)
    assert earth_path.name == "earth_aerial.wbt"
    assert "zaca" in str(zaca_path)


def test_world_consistency(catalog):
    text = WORLD.read_text()
    site = multirotor_site.load_site("vmt_benchmark/vmt_oval.wbt")
    multirotor_site.verify_world(WORLD, site)
    assert 'coordinateSystem "ENU"' in text
    assert "basicTimeStep 8" in text
    assert text.count('controller "<extern>"') == 1
    assert re.search(r'Mavic2Pro \{\s*translation\s+0 0 0\.2\b', text)
    assert 'EXTERNPROTO "ArucoMarker.proto"' in text
    for mid in EXPECTED_IDS:
        assert f'name "aruco_{mid}"' in text
        assert f"aruco_4x4_50_id{mid:02d}.png" in text


def test_textures_decode(catalog):
    margin = float(catalog["margin_fraction"])
    dictionary = aruco.getPredefinedDictionary(aruco.DICT_4X4_50)
    assert catalog["dictionary"] == "DICT_4X4_50"
    assert int(catalog["opencv_dictionary_id"]) == int(aruco.DICT_4X4_50)
    for marker in catalog["markers"]:
        path = WORLD_DIR / marker["texture"]
        assert path.is_file()
        image = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
        assert image is not None
        # On-disk PNG is OpenCV-canonical (no UV pre-flip).
        corners, ids, _ = aruco.detectMarkers(image, dictionary)
        assert ids is not None and len(ids) == 1
        assert int(ids[0][0]) == int(marker["id"])
        h, w = image.shape
        assert h == w
        expected_black = h / (1.0 + 2.0 * margin)
        c = corners[0][0]
        width = float(np.linalg.norm(c[1] - c[0]))
        assert abs(width - expected_black) < 4.0


def test_metric_geometry_and_orientations(catalog):
    L = float(catalog["side_length_m"])
    assert L == pytest.approx(1.5)
    margin = float(catalog["margin_fraction"])
    plane = L * (1.0 + 2.0 * margin)
    assert plane == pytest.approx(1.875)
    object_points = np.array([
        [-L / 2, +L / 2, 0.0],
        [+L / 2, +L / 2, 0.0],
        [+L / 2, -L / 2, 0.0],
        [-L / 2, -L / 2, 0.0],
    ])
    half = plane / 2
    plane_corners = np.array([
        [-half, +half, 0.0],
        [+half, +half, 0.0],
        [+half, -half, 0.0],
        [-half, -half, 0.0],
    ])
    assert list(object_points[0]) == pytest.approx([-L / 2, L / 2, 0.0])
    for marker in catalog["markers"]:
        R = np.array(marker["rotation_matrix_row_major"], float).reshape(3, 3)
        assert abs(np.linalg.det(R) - 1.0) < 1e-8
        assert np.linalg.norm(R @ R.T - np.eye(3)) < 1e-8
        q = np.array(marker["quaternion_wxyz"], float)
        assert abs(np.linalg.norm(q) - 1.0) < 1e-8
        n = R @ np.array([0.0, 0.0, 1.0])
        assert n[2] > 0.05
        assert np.allclose(n, marker["face_normal_enu"], atol=1e-6)
        p = np.array(marker["position_enu_m"], float)
        zs = (p + (R @ plane_corners.T).T)[:, 2]
        assert zs.min() >= -1e-6
        # Black-boundary corners stay on the printed face plane through p.
        face = p + (R @ object_points.T).T
        assert np.allclose([np.linalg.norm(x - p) for x in face],
                           math.sqrt(0.5) * L, atol=1e-9)


def test_catalog_world_consistency(catalog):
    text = WORLD.read_text()
    ids = [int(m["id"]) for m in catalog["markers"]]
    assert len(catalog["markers"]) == len(EXPECTED_IDS)
    assert sorted(ids) == sorted(EXPECTED_IDS)
    assert len(set(ids)) == len(ids)
    blocks = re.findall(r"ArucoMarker \{([^}]*)\}", text, flags=re.S)
    assert len(blocks) == len(EXPECTED_IDS)
    by_name = {}
    for block in blocks:
        name = re.search(r'name "([^"]+)"', block).group(1)
        by_name[name] = block
    for marker in catalog["markers"]:
        block = by_name[f"aruco_{marker['id']}"]
        tr = list(map(float, re.search(r"translation ([^\n]+)", block).group(1).split()))
        rot = list(map(float, re.search(r"rotation ([^\n]+)", block).group(1).split()))
        plane = list(map(float, re.search(r"planeSize ([^\n]+)", block).group(1).split()))
        tex = re.search(r'textureUrl \[ "([^"]+)" \]', block).group(1)
        assert tr == pytest.approx(marker["position_enu_m"], abs=1e-6)
        assert rot == pytest.approx(marker["webots_axis_angle"], abs=1e-6)
        expected_plane = marker["side_length_m"] * (1 + 2 * marker["margin_fraction"])
        assert plane == pytest.approx([expected_plane, expected_plane])
        assert tex == marker["texture"]
        if marker.get("support", {}).get("enabled"):
            assert f'name "aruco_{marker["id"]}_support"' in text
        assert f'name "aruco_{marker["id"]}_board"' in text


def test_original_six_poses_preserved(catalog):
    by_id = {int(m["id"]): m for m in catalog["markers"]}
    for mid in ORIGINAL_IDS:
        assert mid in by_id
        assert by_id[mid]["position_enu_m"] == pytest.approx(
            ORIGINAL_POSES_ENU[mid], abs=1e-9)


def test_ground_dark_matte_grey():
    text = WORLD.read_text()
    # Ground baseColor from build_vmt_oval_world.GROUND_BASE_COLOR.
    assert re.search(
        r'name "ground".*?baseColor\s+0\.27\s+0\.29\s+0\.3\b',
        text, flags=re.S)
    assert "0.55 0.58 0.52" not in text.split("Mavic2Pro")[0]


def test_backing_board_separated_behind_printed_plane():
    """Board Box front face must sit behind Plane (local z=0) along marker −Z."""
    text = WORLD.read_text()
    # Matches build_vmt_oval_world.BOARD_THICKNESS_M / BOARD_GAP_M.
    thick, gap = 0.02, 0.008
    expected_center = -(thick / 2.0 + gap)
    assert expected_center + thick / 2.0 == pytest.approx(-gap)
    for mid in EXPECTED_IDS:
        block = re.search(
            rf'name "aruco_{mid}_board"\s*children \[\s*Pose \{{\s*translation ([^\n]+)',
            text, flags=re.S)
        assert block, f"missing board pose for {mid}"
        tz = float(block.group(1).split()[2])
        assert tz == pytest.approx(expected_center, abs=1e-9)


def test_proto_and_resource_resolution():
    assert PROTO_SRC.is_file()
    assert PROTO_WORLD.is_file()
    assert PROTO_SRC.read_bytes() == PROTO_WORLD.read_bytes()
    assert CATALOG.is_file()
    assert WORLD.is_file()
    for mid in EXPECTED_IDS:
        assert (WORLD_DIR / "textures" / f"aruco_4x4_50_id{mid:02d}.png").is_file()
    # Source-tree resolve_site uses package worlds/, not ament share.
    path, _ = multirotor_site.resolve_site("vmt_benchmark/vmt_oval.wbt")
    assert path.is_file()
    assert (path.parent / "markers_gt.json").is_file()
    assert (path.parent / "ArucoMarker.proto").is_file()
    assert (path.parent / "textures").is_dir()


def _marker_section(text: str) -> str:
    start = text.index("# Takeoff / landing pad")
    end = text.index("Mavic2Pro {")
    return text[start:end]


def test_viewpoint_tracking_follower():
    text = WORLD.read_text()
    vp = re.search(r"Viewpoint \{([^}]*)\}", text, flags=re.S)
    assert vp, "missing Viewpoint"
    block = vp.group(0)
    assert 'follow "webot_robot"' in block
    assert 'followType "Tracking Shot"' in block
    assert "fieldOfView 0.9" in block
    assert 'followType "None"' not in block
    pos = list(map(float, re.search(r"position ([^\n]+)", block).group(1).split()))
    assert pos[0] == pytest.approx(-12.0, abs=0.05)
    assert pos[1] == pytest.approx(5.0, abs=0.05)
    assert pos[2] == pytest.approx(8.2, abs=0.05)


def test_viewpoint_overview_regeneration(catalog):
    marker_before = _marker_section(WORLD.read_text())
    subprocess.run(
        [sys.executable, str(BUILD_SCRIPT), "--overview"],
        cwd=WORLD_DIR,
        check=True,
    )
    overview = WORLD.read_text()
    try:
        vp = re.search(r"Viewpoint \{([^}]*)\}", overview, flags=re.S).group(0)
        assert "position 45 -55 35" in vp
        assert "orientation -0.4 -0.2 0.9 1.2" in vp
        assert 'followType "None"' in vp
        assert re.search(r'follow\s+""', vp) or 'follow ""' in vp
        assert 'follow "webot_robot"' not in vp
        assert _marker_section(overview) == marker_before
        test_metric_geometry_and_orientations(catalog)
        test_earth_and_zaca_unchanged()
    finally:
        subprocess.run([sys.executable, str(BUILD_SCRIPT)], cwd=WORLD_DIR, check=True)


def test_oval_path_fits_footprint():
    _, site = multirotor_site.resolve_site("vmt_benchmark/vmt_oval.wbt")
    samples = [
        (-20, -15), (20, -15), (35, 0), (20, 15), (-20, 15), (-35, 0), (0, 0),
    ]
    for xy in samples:
        assert site.contains(xy), xy
