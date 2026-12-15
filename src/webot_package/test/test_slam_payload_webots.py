"""Focused launch, scene and committed-boundary tests without stepping Webots."""

from dataclasses import asdict
from hashlib import sha256
from io import StringIO
import json
from math import cos, pi, sin
from unittest.mock import Mock

import pytest

from test_fixed_wing_webots_mission import PROFILE, RECTANGLE, WORLD, ROOT
from webot_package import fixed_wing_webots as adapter, mission_runner
from webot_package.fixed_wing_model import Config
from webot_package.fixed_wing_mission import load_run
from webot_package.slam_payload import AircraftPose, Pose, initialize, rotate, step as payload_step
from webot_package.slam_payload_config import load_payload, parse_staged_payload, resolve_payload
from webot_package.slam_payload_webots import NODES, WebotsPayload, axis_angle, payload_scene


def arguments(log):
    return ["--mission", str(RECTANGLE), "--profile", str(PROFILE), "--log", str(log)]


def test_unified_payload_and_legacy_dry_runs(tmp_path, capsys, monkeypatch):
    launch = Mock(side_effect=AssertionError("dry-run started Webots"))
    monkeypatch.setattr(adapter, "_run_mission_process", launch)
    args = [*arguments(tmp_path / "run.jsonl"), "--dry-run"]
    assert mission_runner.main(args) == 0
    old = json.loads(capsys.readouterr().out)
    assert "payload" not in old["resolved"] and "payload" not in old["inputs"]
    assert mission_runner.main([*args, "--payload", "slam-stabilized"]) == 0
    result = json.loads(capsys.readouterr().out)
    resolved = result["resolved"]["payload"]
    assert resolved["configuration"]["mount"]["heading_policy"] == "follow_aircraft"
    assert resolved["range_initializer_geometry_compatible"]
    assert result["inputs"]["payload"] == resolved["mount_source"]
    assert result["inputs"]["payload_assembly"] == resolved["assembly_source"]
    assert not list(tmp_path.iterdir())
    launch.assert_not_called()


def test_invalid_payload_and_sensor_without_payload(tmp_path, capsys):
    args = [*arguments(tmp_path / "run.jsonl"), "--dry-run", "--payload", "absent"]
    with pytest.raises(SystemExit) as rejected:
        mission_runner.main(args)
    assert rejected.value.code == 2
    assert "cannot read" in capsys.readouterr().err
    with pytest.raises(SystemExit) as rejected:
        mission_runner.main([*args[:-2], "--sensors", "slam-sensors-default"])
    assert rejected.value.code == 2
    assert "--sensors requires --payload" in capsys.readouterr().err


def test_custom_sources_staged_verbatim_and_latched(tmp_path, monkeypatch):
    _, mount, assembly = resolve_payload("slam-stabilized")
    mount_path, assembly_path = tmp_path / "custom.json", tmp_path / "geometry.json"
    data = json.loads(mount.data)
    data["sensor_assembly"] = "./geometry.json"
    mount_bytes = json.dumps(data).encode() + b"\n"
    mount_path.write_bytes(mount_bytes)
    assembly_path.write_bytes(assembly.data)

    def run(command, env, directory, log_path):
        mount_path.write_text("{}")
        assembly_path.write_text("{}")
        assert (directory / "payload.json").read_bytes() == mount_bytes
        assert (directory / "payload_assembly.json").read_bytes() == assembly.data
        restored = parse_staged_payload((directory / "payload.json").read_bytes(),
                                        (directory / "payload_assembly.json").read_bytes())
        assert restored == load_payload("slam-stabilized")
        metadata = json.loads(log_path.read_text())["payload"]
        assert metadata["mount_source"]["sha256"] == sha256(mount_bytes).hexdigest()
        proto = directory / "protos/FixedWingKinematic.proto"
        assert not proto.is_symlink()
        text = proto.read_text()
        assert text.count("rotation IS slamMountRotation") == 1
        assert all(text.count(f"DEF {name} Pose") == 1 for name in NODES.values())
        return 0

    monkeypatch.setattr(adapter, "_run_mission_process", run)
    assert adapter.main([*arguments(tmp_path / "run.jsonl"), "--payload", str(mount_path)]) == 0


def test_scene_keeps_legacy_proto_and_carries_rotating_offset(tmp_path):
    spec = load_run(RECTANGLE, PROFILE, WORLD, Config())
    initial = spec.initial.tracking.snapshot
    world = adapter._stage_world(tmp_path, WORLD, Config(), initial)
    assert (tmp_path / "protos/FixedWingKinematic.proto").is_symlink()
    assert "slamMountRotation" not in world.read_text()
    text = payload_scene(load_payload("slam-rigid"))
    assert text.index("DEF PAYLOAD_MOUNT") < text.index("DEF SLAM_ADJUSTABLE") < text.index("DEF SLAM_PAYLOAD")
    assert text.index("DEF SLAM_PAYLOAD") < text.index("DEF SLAM_CAMERA_OPTICAL")
    assert "Physics" not in text and "boundingObject" not in text


def _matrix(pose):
    basis = ((1, 0, 0), (0, 1, 0), (0, 0, 1))
    columns = [rotate(pose.quaternion_xyzw, axis) for axis in basis]
    return tuple(x for row in zip(*columns) for x in row)


def test_noncommuting_pose_and_readback_mismatch():
    assert axis_angle((0, sin(pi/4), 0, cos(pi/4))) == pytest.approx((0, 1, 0, pi/2))
    assert axis_angle((0, 0, 0, 1)) == (0, 0, 1, 0)
    config = load_payload("slam-ideal-stabilized")
    # Rz(90°) Rx(90°): body +Z maps to world +X.
    body = Pose((5, 6, 7), (0.5, 0.5, 0.5, 0.5))
    state = initialize(config, AircraftPose(.008, body))
    actual = {
        "pivot": Pose((4.5, 6, 7), (.5, .5, .5, .5)),
        "payload": Pose((4.5, 6, 6.92), (0, 0, sin(pi/4), cos(pi/4))),
        "ahrs": Pose((4.5, 6, 6.92), (0, 0, sin(pi/4), cos(pi/4))),
        "camera": Pose((4.5, 6.1, 6.92), (1, 0, 0, 0)),
        "laser": Pose((4.5, 6.1, 6.92), (-.5, .5, .5, .5)),
    }
    nodes = {NODES[name]: Mock(getPosition=Mock(return_value=value.position_m),
                              getOrientation=Mock(return_value=_matrix(value)))
             for name, value in actual.items()}
    nodes["SLAM_ADJUSTABLE"] = Mock()
    robot = Mock(getFromProtoDef=Mock(side_effect=nodes.get))
    handle = WebotsPayload(robot)
    row = {"tick": 1, "webots_time_s": .008, "webots_position": body.position_m,
           "webots_orientation": _matrix(body)}
    result = handle.read(state, row)
    assert result["actual"]["payload"]["position_m"] == pytest.approx(actual["payload"].position_m)
    assert result["beam_direction_enu"] == pytest.approx((0, 0, -1))
    assert result["pose_errors"]["camera"]["rotation_rad"] < 1e-12
    nodes["SLAM_CAMERA_OPTICAL"].getPosition.return_value = (4.5, 6.13, 6.92)
    with pytest.raises(RuntimeError, match="consistency failure at tick 1"):
        handle.read(state, row)


@pytest.mark.parametrize("failure", ["aircraft", "payload", "readback", None])
def test_one_boundary_owner_and_rejected_candidates(tmp_path, monkeypatch, failure):
    spec = load_run(RECTANGLE, PROFILE, WORLD, Config())
    sim = Mock(getBasicTimeStep=Mock(return_value=8))
    stop = tmp_path / "cancel"
    events = []
    handle = Mock()
    original = adapter.step

    def aircraft_step(*args):
        if failure == "aircraft":
            raise ValueError("aircraft candidate failure")
        return original(*args)

    def candidate_step(state, aircraft):
        if failure == "payload":
            raise ValueError("payload candidate failure")
        return payload_step(state, aircraft)

    def sim_step(_ms):
        events.append("step")
        stop.touch()
        return 0

    def read(state, row):
        assert state.snapshot.aircraft.time_s == pytest.approx(row["webots_time_s"])
        events.append(f"read-{row['tick']}")
        if failure == "readback" and row["tick"]:
            raise RuntimeError("payload read-back consistency failure")
        return {"actual": asdict(state.snapshot.payload)}

    def row(_sim, _node, _translation, _rotation, _snapshot, _command, tick):
        return dict(tick=tick, webots_time_s=tick*.008, position_error_m=0, field_error_m=0,
                    orientation_error_rad=0, time_error_s=0)
    sim.step.side_effect = sim_step
    handle.queue.side_effect = lambda _state: events.append("queue")
    handle.read.side_effect = read
    monkeypatch.setattr(adapter, "WebotsPayload", lambda _node: handle)
    monkeypatch.setattr(adapter, "step", aircraft_step)
    monkeypatch.setattr(adapter.slam_payload, "step", candidate_step)
    monkeypatch.setattr(adapter, "_pose_row", row)
    config = load_payload("slam-stabilized")
    log = StringIO()
    terminal = adapter._execute_mission(sim, spec, log, stop, set(), None, False, payload_config=config)
    if failure in ("aircraft", "payload"):
        assert events == ["read-0"]
    else:
        assert events == ["read-0", "queue", "step", "read-1"]
    assert terminal["last_valid_tick"] == (0 if failure else 1)
    assert len(log.getvalue().splitlines()) == (1 if failure else 2)
