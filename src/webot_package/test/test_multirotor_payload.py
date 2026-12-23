from pathlib import Path
from math import cos, sin
import json

import pytest

from webot_package import slam_payload as model
from webot_package import mission_runner, multirotor_webots as adapter
from webot_package.multirotor_payload import committed_state, mounted
from webot_package.slam_payload_config import _load, load_payload

ROOT = Path(__file__).resolve().parents[3]


def test_held_input_ideal_retains_actual_attitude_lag():
    geometry, _, _ = _load("mc-mavic", "attachments")
    config = mounted(load_payload("slam-ideal-stabilized"), geometry)
    initial = model.initialize(config, model.AircraftPose(0, model.Pose()))
    next_pose = model.AircraftPose(.008, model.Pose((3, 4, 5), (sin(.1), 0, 0, cos(.1))))
    evidence = committed_state(initial, next_pose).snapshot
    assert evidence.aircraft == next_pose
    assert evidence.relative_quaternion_xyzw == initial.snapshot.relative_quaternion_xyzw
    assert evidence.pivot.position_m == pytest.approx((3.16, 4+.09*sin(.2), 5-.09*cos(.2)))
    assert evidence.target_error_rad == pytest.approx(.2)
    assert model.rotation_distance(evidence.ahrs.quaternion_xyzw, next_pose.pose.quaternion_xyzw) < 1e-12


@pytest.mark.parametrize("profile,executor", [
    ("docs/fixtures/vslam-mission-a4a/mc-3.profile.json", "velocity"),
    ("docs/fixtures/vslam-mission-a4a/mc-3.profile.json", "unified"),
])
def test_both_executors_preflight_and_private_staging(tmp_path, monkeypatch, capsys, profile, executor):
    original = adapter.stage

    def view_stage(directory, *args, **kwargs):
        settings = json.loads((directory / "payload_attachment.json").read_text())
        assert settings["pivot"]["position_m"] == [.16, 0, -.09]
        assert (directory / "sensors.json").is_file()
        path, digest = original(directory, *args, **kwargs)
        world = path.read_text()
        scene = world[world.index("bodySlot ["):world.index("cameraSlot [")]
        assert "supervisor TRUE" in world
        assert "SLAM_ADJUSTABLE" in scene and "SLAM_AHRS" in scene
        assert "physics" not in scene and "boundingObject" not in scene and "Solid" not in scene
        assert 'name "ds0"' in world
        return path, digest

    monkeypatch.setattr(adapter, "stage", view_stage)
    monkeypatch.setattr(adapter.subprocess, "run", lambda *a, **kw: pytest.fail("dry-run launched Webots"))
    assert mission_runner.main([
        "--mission", str(ROOT / "docs/fixtures/vslam-mission-a4a/east.mission.json"),
        "--profile", str(ROOT / profile), "--executor", executor,
        "--payload", "slam-stabilized", "--sensors", "slam-sensors-inertial-only",
        "--log", str(tmp_path / "experiment.jsonl"), "--dry-run"]) == 0
    result = json.loads(capsys.readouterr().out)
    assert result["resolved"]["sensors"]["imu"]["selection"] == "default"
    assert result["resolved"]["payload"]["timing"] == "held_previous_body_pose"
    assert result["resolved"]["payload"]["attachment_source"] == result["inputs"]["payload_attachment"]
    assert not list(tmp_path.iterdir())
