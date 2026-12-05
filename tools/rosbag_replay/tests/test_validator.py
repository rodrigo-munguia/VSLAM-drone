"""Streaming validator integration tests."""
from __future__ import annotations

import json
import textwrap
from pathlib import Path

import pytest
import yaml

from tests.bag_factory import (
    _alt,
    _cam_info,
    _image,
    _imu,
    _range,
    minimal_valid_bag,
    write_bag,
)
from vslam_replay.config_loader import load_replay_config
from vslam_replay.diagnostics import Severity
from vslam_replay.validator import validate_dataset

pytestmark = pytest.mark.usefixtures("repo_root", "require_rosbag2")


def _write_cfg(tmp: Path, streams: dict, profile: str = "localslam_no_velocity") -> Path:
    manifest = Path(__file__).resolve().parents[1] / "config/test_calibration_manifest.yaml"
    cfg = {
        "profiles": {"dataset_profile": profile},
        "calibration_manifest": str(manifest),
        "estimator": {
            "localslam_params": "config/quad_params_no_velocity_tfa300l.yaml",
            "calibration_source": "camera_info",
            "camera_info_image_path": "raw",
            "altitude_input_mode": "derived_altitude",
        },
        "streams": streams,
    }
    p = tmp / "replay.yaml"
    p.write_text(yaml.dump(cfg), encoding="utf-8")
    return p


def _minimal_streams(prefix: str = "") -> dict:
    p = prefix
    return {
        "monocular_camera": {
            "bag_topic": f"{p}/cam/image",
            "message_type": "sensor_msgs/msg/Image",
        },
        "camera_calibration": {
            "bag_topic": f"{p}/cam/camera_info",
            "message_type": "sensor_msgs/msg/CameraInfo",
        },
        "imu_attitude": {
            "bag_topic": f"{p}/imu",
            "message_type": "sensor_msgs/msg/Imu",
        },
        "altitude_relative": {
            "bag_topic": f"{p}/alt",
            "message_type": "mavros_msgs/msg/Altitude",
        },
        "downward_range": {
            "bag_topic": f"{p}/rng",
            "message_type": "sensor_msgs/msg/Range",
        },
    }


def test_valid_minimum_dataset(tmp_path, repo_root):
    bag = minimal_valid_bag(tmp_path / "good")
    cfg = load_replay_config(_write_cfg(tmp_path, _minimal_streams()))
    res = validate_dataset(bag, cfg, output_dir=tmp_path / "out")
    assert res.success
    assert res.effective_localslam_yaml is not None
    with open(res.effective_localslam_yaml, encoding="utf-8") as fh:
        eff = yaml.safe_load(fh)
    params = eff["/EKFslam"]["ros__parameters"]
    assert params["Range_assoc_max_m"] == 150.0
    assert "/lslam" not in params


def test_missing_mandatory_topic(tmp_path):
    bag = minimal_valid_bag(tmp_path / "bag")
    streams = _minimal_streams()
    streams["downward_range"]["bag_topic"] = "/missing/rng"
    cfg = load_replay_config(_write_cfg(tmp_path, streams))
    res = validate_dataset(bag, cfg)
    assert not res.success
    assert any(f.code == "TOPIC_MISSING" for f in res.collector.findings)


def test_wrong_message_type_metadata(tmp_path):
    bag = minimal_valid_bag(tmp_path / "bag")
    streams = _minimal_streams()
    streams["imu_attitude"]["message_type"] = "sensor_msgs/msg/Range"
    cfg = load_replay_config(_write_cfg(tmp_path, streams))
    res = validate_dataset(bag, cfg)
    assert not res.success


def test_two_cameras_explicit_selection(tmp_path):
    uri = tmp_path / "dual"
    write_bag(
        uri,
        {
            "/cam_a/image": [("sensor_msgs/msg/Image", _image(1))],
            "/cam_b/image": [("sensor_msgs/msg/Image", _image(1))],
            "/cam_a/camera_info": [("sensor_msgs/msg/CameraInfo", _cam_info(1))],
            "/imu": [("sensor_msgs/msg/Imu", _imu(1))],
            "/alt": [("mavros_msgs/msg/Altitude", _alt(1))],
            "/rng": [("sensor_msgs/msg/Range", _range(1))],
        },
    )
    streams = _minimal_streams()
    streams["monocular_camera"]["bag_topic"] = "/cam_a/image"
    streams["camera_calibration"]["bag_topic"] = "/cam_a/camera_info"
    manifest = Path(__file__).resolve().parents[1] / "config/test_calibration_manifest.yaml"
    man = yaml.safe_load(manifest.read_text())
    man["streams"]["image_topic"] = "/cam_a/image"
    man["streams"]["camera_info_topic"] = "/cam_a/camera_info"
    man_path = tmp_path / "manifest.yaml"
    man_path.write_text(yaml.dump(man), encoding="utf-8")
    cfg_path = _write_cfg(tmp_path, streams)
    cfg_doc = yaml.safe_load(cfg_path.read_text())
    cfg_doc["calibration_manifest"] = str(man_path)
    cfg_path.write_text(yaml.dump(cfg_doc), encoding="utf-8")
    cfg = load_replay_config(cfg_path)
    res = validate_dataset(uri, cfg)
    assert res.success


def test_image_resolution_mismatch(tmp_path):
    uri = tmp_path / "bag"
    write_bag(
        uri,
        {
            "/cam/image": [("sensor_msgs/msg/Image", _image(1, 40, 30))],
            "/cam/camera_info": [("sensor_msgs/msg/CameraInfo", _cam_info(1, 50, 30))],
            "/imu": [("sensor_msgs/msg/Imu", _imu(1))],
            "/alt": [("mavros_msgs/msg/Altitude", _alt(1))],
            "/rng": [("sensor_msgs/msg/Range", _range(1))],
        },
    )
    cfg = load_replay_config(_write_cfg(tmp_path, _minimal_streams()))
    res = validate_dataset(uri, cfg)
    assert not res.success


def test_backward_timestamp(tmp_path):
    uri = tmp_path / "bag"
    write_bag(
        uri,
        {
            "/cam/image": [
                ("sensor_msgs/msg/Image", _image(2)),
                ("sensor_msgs/msg/Image", _image(1)),
            ],
            "/cam/camera_info": [("sensor_msgs/msg/CameraInfo", _cam_info(2))],
            "/imu": [("sensor_msgs/msg/Imu", _imu(2)), ("sensor_msgs/msg/Imu", _imu(1))],
            "/alt": [("mavros_msgs/msg/Altitude", _alt(2))],
            "/rng": [("sensor_msgs/msg/Range", _range(2))],
        },
        log_times_ns={
            ("/cam/image", 0): 1_000_000_000,
            ("/cam/image", 1): 2_000_000_000,
            ("/imu", 0): 1_000_000_000,
            ("/imu", 1): 2_000_000_000,
        },
    )
    cfg = load_replay_config(_write_cfg(tmp_path, _minimal_streams()))
    res = validate_dataset(uri, cfg)
    assert not res.success


def test_invalid_imu_no_orientation(tmp_path):
    uri = tmp_path / "bag"
    bad = _imu(1)
    bad.orientation_covariance[0] = -1.0
    write_bag(
        uri,
        {
            "/cam/image": [("sensor_msgs/msg/Image", _image(1))],
            "/cam/camera_info": [("sensor_msgs/msg/CameraInfo", _cam_info(1))],
            "/imu": [("sensor_msgs/msg/Imu", bad)],
            "/alt": [("mavros_msgs/msg/Altitude", _alt(1))],
            "/rng": [("sensor_msgs/msg/Range", _range(1))],
        },
    )
    cfg = load_replay_config(_write_cfg(tmp_path, _minimal_streams()))
    res = validate_dataset(uri, cfg)
    assert not res.success


def test_warning_only_success(tmp_path):
    uri = tmp_path / "bag"
    msgs = []
    for i in range(10):
        msgs.append(("sensor_msgs/msg/Range", _range(i + 1, rng=2.0)))
    write_bag(
        uri,
        {
            "/cam/image": [("sensor_msgs/msg/Image", _image(i)) for i in range(1, 11)],
            "/cam/camera_info": [
                ("sensor_msgs/msg/CameraInfo", _cam_info(i)) for i in range(1, 11)
            ],
            "/imu": [("sensor_msgs/msg/Imu", _imu(i)) for i in range(1, 11)],
            "/alt": [("mavros_msgs/msg/Altitude", _alt(i)) for i in range(1, 11)],
            "/rng": msgs,
        },
    )
    cfg = load_replay_config(_write_cfg(tmp_path, _minimal_streams()))
    res = validate_dataset(uri, cfg)
    assert res.success
    assert any(f.severity.value == "WARNING" for f in res.collector.findings)


def test_json_report(tmp_path):
    bag = minimal_valid_bag(tmp_path / "bag")
    cfg = load_replay_config(_write_cfg(tmp_path, _minimal_streams()))
    out = tmp_path / "report"
    res = validate_dataset(bag, cfg, output_dir=out)
    from vslam_replay.report import write_json_report

    write_json_report(res, out / "validation_report.json")
    data = json.loads((out / "validation_report.json").read_text())
    assert "success" in data and "timing" in data


def test_fatal_at_end_of_bag(tmp_path):
    uri = tmp_path / "bag"
    bad_img = _image(10)
    bad_img.encoding = "bgr8"
    write_bag(
        uri,
        {
            "/cam/image": [("sensor_msgs/msg/Image", _image(i)) for i in range(1, 10)]
            + [("sensor_msgs/msg/Image", bad_img)],
            "/cam/camera_info": [
                ("sensor_msgs/msg/CameraInfo", _cam_info(i)) for i in range(1, 10)
            ],
            "/imu": [("sensor_msgs/msg/Imu", _imu(i)) for i in range(1, 10)],
            "/alt": [("mavros_msgs/msg/Altitude", _alt(i)) for i in range(1, 10)],
            "/rng": [("sensor_msgs/msg/Range", _range(i)) for i in range(1, 10)],
        },
    )
    cfg = load_replay_config(_write_cfg(tmp_path, _minimal_streams()))
    res = validate_dataset(uri, cfg)
    assert not res.success


def test_velocity_profile_requires_stream(tmp_path, repo_root):
    bag = minimal_valid_bag(tmp_path / "bag")
    streams = _minimal_streams()
    cfg = load_replay_config(
        _write_cfg(tmp_path, streams, profile="localslam_with_velocity")
    )
    res = validate_dataset(bag, cfg)
    assert not res.success


def test_ground_truth_optional(tmp_path):
    bag = minimal_valid_bag(tmp_path / "bag")
    streams = _minimal_streams()
    streams["ground_truth_odom"] = {
        "required": False,
        "bag_topic": "/truth/odom",
        "message_type": "nav_msgs/msg/Odometry",
    }
    cfg = load_replay_config(_write_cfg(tmp_path, streams))
    res = validate_dataset(bag, cfg)
    assert res.success


def test_bag_mtimes_unchanged(tmp_path):
    bag = minimal_valid_bag(tmp_path / "bag")
    mcap = list(bag.glob("*.mcap"))[0]
    before = mcap.stat().st_mtime_ns
    cfg = load_replay_config(_write_cfg(tmp_path, _minimal_streams()))
    validate_dataset(bag, cfg)
    after = mcap.stat().st_mtime_ns
    assert before == after