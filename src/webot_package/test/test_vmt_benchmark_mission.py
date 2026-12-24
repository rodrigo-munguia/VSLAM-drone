"""VMT-IMPL-A8a2: oval mission, payload sensors, and nadir optical checks."""

from __future__ import annotations

import json
import math
from io import StringIO
from pathlib import Path
from contextlib import redirect_stdout
from unittest.mock import patch

import pytest

from webot_package import mission_runner, multirotor_site
from webot_package.mission_contract import load_mission, load_profile
from webot_package.mission_geometry import compile_mission
from webot_package.multirotor_guidance import prepare
from webot_package.payload_ros import calibration
from webot_package.slam_payload import OPTICAL_FORWARD, rotate
from webot_package.slam_payload_config import load_payload, load_sensor_assembly
from webot_package.slam_sensor_config import resolve_sensors

DOCS = Path(__file__).resolve().parents[3] / "docs"
FIXTURES = DOCS / "fixtures" / "vmt-benchmark-a8a2"
MISSION = FIXTURES / "vmt-oval-3lap.mission.json"
PROFILE = FIXTURES / "vmt-tangent-3.profile.json"
SMOKE_MISSION = FIXTURES / "vmt-camera-smoke.mission.json"
EXPECTED_LAP_M = 2 * 40.0 + 2 * math.pi * 15.0


def _prepare(mission_path, profile_path=PROFILE):
    _, site = multirotor_site.resolve_site("vmt_benchmark/vmt_oval.wbt")
    return prepare(
        load_mission(mission_path), load_profile(profile_path),
        accel_limit=4.5, tilt_limit=math.radians(25), gravity=9.81,
        experimental_speed=True, experimental_headroom=True,
        tangent_heading=True, mixed_actions=True, site=site)


def test_oval_mission_preflight_and_geometry():
    plan = _prepare(MISSION)
    meta = plan.metadata()
    assert meta["moving_blocks"] == 3
    assert plan.takeoff is not None and plan.landing is not None
    circuit = next(s for s in plan.sections if s.closed)
    assert circuit.laps == 3
    assert circuit.one_lap_length == pytest.approx(EXPECTED_LAP_M, rel=1e-6)
    assert circuit.length == pytest.approx(3 * EXPECTED_LAP_M, rel=1e-6)
    # Internal circuit seams are tangent-continuous (compile would have failed otherwise).
    compiled = compile_mission(load_mission(MISSION))
    oval = next(
        entry for entry in compiled.entries
        if hasattr(entry, "sections") and any(s.closed for s in entry.sections))
    closed = next(s for s in oval.sections if s.closed)
    assert len(closed.segments) == 4


def test_entry_exit_and_profile_compatibility():
    plan = _prepare(MISSION)
    actions = plan.metadata()["actions"]
    kinds = [a["kind"] for a in actions]
    assert kinds[0] == "vertical_takeoff" and kinds[-1] == "vertical_land"
    assert "stop" in kinds
    profile = load_profile(PROFILE)
    assert profile.heading.type == "path_tangent"
    assert profile.guidance == "continuous_holonomic"
    assert profile.speed.target_mps == 3
    assert profile.speed.max_mps == 7


def test_camera_smoke_mission_preflight():
    plan = _prepare(SMOKE_MISSION)
    # Hover at cruise-floor 10 m AGL for denser ArUco sampling; oval mission stays at 12 m.
    assert plan.takeoff.end[2] == 10.0
    assert any(a["kind"] == "hover" for a in plan.metadata()["actions"])


def test_mission_runner_dry_run(tmp_path):
    log = tmp_path / "flight.jsonl"
    out = StringIO()
    with redirect_stdout(out), patch("subprocess.Popen") as process:
        assert mission_runner.main([
            "--mission", str(MISSION),
            "--profile", str(PROFILE),
            "--configuration", "mc-continuous",
            "--executor", "velocity",
            "--environment", "vmt_benchmark/vmt_oval.wbt",
            "--payload", "slam-rigid",
            "--sensors", "slam-sensors-vmt-nav-zero",
            "--render",
            "--log", str(log),
            "--dry-run",
        ]) == 0
    process.assert_not_called()
    manifest = json.loads(out.getvalue())
    assert manifest["status"] == "preflight_only"
    assert manifest["registered_site"]["registration"] == "vmt-benchmark"


def test_nadir_optical_axes_match_desired_r_bc():
    assembly = load_sensor_assembly("slam-default")
    q = assembly.camera.quaternion_xyzw
    # Desired: +X_opt→−Y, +Y_opt→−X, +Z_opt→−Z (body FLU).
    assert rotate(q, (1.0, 0.0, 0.0)) == pytest.approx((0.0, -1.0, 0.0), abs=1e-9)
    assert rotate(q, (0.0, 1.0, 0.0)) == pytest.approx((-1.0, 0.0, 0.0), abs=1e-9)
    assert rotate(q, OPTICAL_FORWARD) == pytest.approx((0.0, 0.0, -1.0), abs=1e-9)
    # Proper rotation (orthonormal, det +1) via basis columns.
    cols = [rotate(q, axis) for axis in ((1, 0, 0), (0, 1, 0), (0, 0, 1))]
    R = [[cols[j][i] for j in range(3)] for i in range(3)]
    det = (
        R[0][0] * (R[1][1] * R[2][2] - R[1][2] * R[2][1])
        - R[0][1] * (R[1][0] * R[2][2] - R[1][2] * R[2][0])
        + R[0][2] * (R[1][0] * R[2][1] - R[1][1] * R[2][0]))
    assert det == pytest.approx(1.0, abs=1e-9)
    n = math.sqrt(sum(c * c for c in q))
    assert n == pytest.approx(1.0, abs=1e-12)


def test_rigid_payload_reuses_slam_default_assembly():
    payload = load_payload("slam-rigid")
    assert payload.assembly.id == "slam-default"
    assert payload.mount.mode == "rigid"


def test_vmt_sensor_profiles_camera_and_navigation():
    for name, sigma_xy, sigma_z in (
            ("slam-sensors-vmt-nav-zero", 0.0, 0.0),
            ("slam-sensors-vmt-nav", 0.5, 0.05),
            ("slam-sensors-vmt-nav-xy50", 0.5, 0.0)):
        meta, _ = resolve_sensors(name, None, None, render=True)
        cam = meta["configuration"]["camera"]
        nav = meta["configuration"]["navigation"]
        assert cam["enabled"] is True
        assert cam["width"] == 640 and cam["height"] == 360
        assert cam["sampling_period_ms"] == 32
        assert cam["horizontal_fov_rad"] == pytest.approx(math.pi / 2, rel=1e-9)
        assert nav["enabled"] is True
        assert nav["sigma_xy_m"] == sigma_xy
        assert nav["sigma_z_m"] == sigma_z
        assert nav["reference"] == "payload_ahrs"
        assert nav["frame_id"] == "odom"
        cal = calibration(cam)
        assert cal["width"] == 640 and cal["height"] == 360
        fx = 640 / (2 * math.tan(cam["horizontal_fov_rad"] / 2))
        assert cal["k"][0] == pytest.approx(fx, rel=1e-9)
        assert cal["k"][4] == pytest.approx(fx, rel=1e-9)


def test_default_sensor_profiles_unchanged():
    meta, _ = resolve_sensors("slam-sensors-nav-cam", None, None, render=True)
    cam = meta["configuration"]["camera"]
    assert cam["width"] == 400 and cam["height"] == 240
    meta0, _ = resolve_sensors("slam-sensors-nav-zero", None, None, render=False)
    assert meta0["configuration"]["camera"]["enabled"] is False
    assert meta0["configuration"]["navigation"]["sigma_xy_m"] == 0.0


def test_earth_zaca_registration_regression():
    _, earth = multirotor_site.resolve_site("earth_aerial.wbt")
    _, zaca = multirotor_site.resolve_site("zaca/zaca_aerial.wbt")
    assert earth.cruise_z_m == (35.0, 75.0)
    assert zaca.registration == "zaca-entrance"
