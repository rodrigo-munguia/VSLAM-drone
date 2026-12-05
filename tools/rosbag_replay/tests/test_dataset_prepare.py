"""Dataset preparation integration tests."""
from __future__ import annotations

import json
from pathlib import Path

import pytest
import yaml

from tests.bag_factory import _alt, _cam_info, _image, _imu, _range, write_bag
from tests.test_validator import _minimal_streams, _write_cfg
from vslam_replay.config_loader import load_replay_config
from vslam_replay.dataset_prepare import prepare_dataset
from vslam_replay.diagnostics import Severity
from vslam_replay.validator import validate_dataset

pytestmark = pytest.mark.usefixtures("repo_root", "require_rosbag2")


def _domain_mismatch_bag(uri: Path) -> None:
    """Sim-relative header.stamp with absolute log times and slight rate drift."""
    topics = {}
    log = {}
    seq = {}
    t0_acq = 50_000_000_000
    t0_rec = 1_796_248_900_000_000_000
    for i in range(20):
        acq = t0_acq + i * 62_000_000
        rec = t0_rec + int(i * 63_000_000 * 1.021)
        sec = int(acq // 1_000_000_000)
        nsec = int(acq % 1_000_000_000)
        topics.setdefault("/cam/image", []).append(("sensor_msgs/msg/Image", _image(sec)))
        topics.setdefault("/cam/camera_info", []).append(
            ("sensor_msgs/msg/CameraInfo", _cam_info(sec))
        )
        topics.setdefault("/imu", []).append(("sensor_msgs/msg/Imu", _imu(sec, nsec=nsec)))
        topics.setdefault("/alt", []).append(("mavros_msgs/msg/Altitude", _alt(sec)))
        topics.setdefault("/rng", []).append(("sensor_msgs/msg/Range", _range(sec)))
        for tp in ("/cam/image", "/cam/camera_info", "/imu", "/alt", "/rng"):
            idx = seq.get(tp, 0)
            log[(tp, idx)] = rec
            seq[tp] = idx + 1
    # backward attitude in log order, fixed after prepare
    topics["/imu"].append(
        ("sensor_msgs/msg/Imu", _imu(50, nsec=717_000_000))
    )
    topics["/imu"].append(
        ("sensor_msgs/msg/Imu", _imu(50, nsec=718_000_000))
    )
    log[("/imu", 20)] = t0_rec + 21 * 63_000_000
    log[("/imu", 21)] = t0_rec + 22 * 63_000_000
    write_bag(uri, topics, log_times_ns=log)


def test_prepare_aligns_storage_to_acquisition(tmp_path):
    src = tmp_path / "src"
    out = tmp_path / "prepared"
    _domain_mismatch_bag(src)
    cfg_path = _write_cfg(tmp_path, _minimal_streams())
    res = prepare_dataset(src, cfg_path, out)
    assert res.success, res.error
    prep_cfg = yaml.safe_load(cfg_path.read_text())
    prep_cfg["dataset"] = {"prepared": True}
    prep_yaml = tmp_path / "prepared_replay.yaml"
    prep_yaml.write_text(yaml.dump(prep_cfg), encoding="utf-8")
    vcfg = load_replay_config(prep_yaml, bag_override=str(out))
    val = validate_dataset(out, vcfg, output_dir=tmp_path / "vout")
    assert not any(f.code == "CLOCK_DOMAIN" for f in val.collector.findings)
    assert not any(f.code == "STAMP_BACKWARD" for f in val.collector.findings)


def test_original_bag_still_fails_clock_and_backward(tmp_path):
    src = tmp_path / "src"
    _domain_mismatch_bag(src)
    cfg_path = _write_cfg(tmp_path, _minimal_streams())
    vcfg = load_replay_config(cfg_path, bag_override=str(src))
    val = validate_dataset(src, vcfg)
    codes = {f.code for f in val.collector.findings if f.severity == Severity.FATAL}
    assert "CLOCK_DOMAIN" in codes
    assert "STAMP_BACKWARD" in codes


def test_payload_preserved(tmp_path):
    src = tmp_path / "src"
    out = tmp_path / "prepared"
    _domain_mismatch_bag(src)
    cfg_path = _write_cfg(tmp_path, _minimal_streams())
    assert prepare_dataset(src, cfg_path, out).success
    report = json.loads((out.parent / "preparation_report.json").read_text())
    assert report["message_counts_source"]["/cam/image"] == report["message_counts_prepared"]["/cam/image"]


def test_reject_existing_output(tmp_path):
    src = tmp_path / "src"
    out = tmp_path / "prepared"
    _domain_mismatch_bag(src)
    cfg_path = _write_cfg(tmp_path, _minimal_streams())
    out.mkdir()
    res = prepare_dataset(src, cfg_path, out)
    assert not res.success