"""Native ros2-uav-slam-dataset/1.0.0 ingestion and validation."""
from __future__ import annotations

from pathlib import Path

import pytest

from vslam_replay.dataset_v1 import (
    DATASET_SCHEMA,
    build_streams_from_native,
    extrinsics_from_v1_camera,
    intrinsics_from_v1_camera,
    load_native_package,
)
from vslam_replay.lifecycle_events import parse_events_yaml
from vslam_replay.extrinsic_conversion import verify_mono_cam_params


@pytest.fixture
def sample_manifest_yaml(tmp_path: Path) -> Path:
    root = tmp_path / "ds-test"
    root.mkdir()
    (root / "dataset.yaml").write_text(
        """
schema_id: ros2-uav-slam-dataset/1.0.0
dataset_id: ds-test
created_utc: '2026-01-01T00:00:00Z'
source: {kind: other_sim, system: test, vehicle: quad}
recording: {class: excerpt}
clock:
  acquisition: {name: acquisition, epoch: sim_zero, stamp_field: header.stamp}
  bag_storage: {field: recv_timestamp, relation_to_acquisition: transport_delay}
  playback: {player_clock_follows: bag_storage}
bag: {path: bag, storage: mcap}
calibration: calibration.yaml
events: events.yaml
frames:
  body: base_link
  world: odom
  convention: {body: flu, world: enu, camera_optical: ros_optical}
capabilities: [monocular_visual, attitude, downward_range]
sensors:
  - {id: cam0, role: monocular_camera, topic: /cam/image, type: sensor_msgs/msg/Image,
     frame: camera_optical, calibration_ref: cam0}
  - {id: cam0_info, role: camera_info, topic: /cam/info, type: sensor_msgs/msg/CameraInfo,
     frame: camera_optical, pair: cam0, calibration_ref: cam0}
  - {id: ahrs0, role: attitude, topic: /att, type: sensor_msgs/msg/Imu, frame: base_link,
     calibration_ref: ahrs0}
  - {id: range0, role: downward_range, topic: /rng, type: sensor_msgs/msg/Range,
     frame: camera_optical, calibration_ref: range0}
""",
        encoding="utf-8",
    )
    (root / "calibration.yaml").write_text(
        """
schema_id: ros2-uav-slam-calibration/1.0.0
body_frame: base_link
tf_authority: file
intrinsics_authority: file
sensors:
  cam0:
    model: pinhole
    image_geometry: raw
    width: 480
    height: 270
    fx: 341.27
    fy: 341.27
    cx: 240.0
    cy: 135.0
    distortion_model: plumb_bob
    D: [0.0, 0.0, 0.0, 0.0, 0.0]
    optical_frame: camera_optical
    parent_frame: base_link
    T_parent_child:
      translation_m: [0.0, 0.0, -0.048]
      rotation_xyzw: [0.7071067811865475, 0.7071067811865476, 0.0, 0.0]
  ahrs0:
    imu_frame: base_link
    orientation_frame: base_link
    orientation_convention: enu_flu
    quantity: ahrs_orientation
    T_parent_child:
      translation_m: [0.0, 0.0, 0.0]
      rotation_xyzw: [0.0, 0.0, 0.0, 1.0]
  range0:
    quantity: slant_range
    frame: camera_optical
    parent_frame: base_link
    T_parent_child:
      translation_m: [0.0, 0.0, -0.048]
      rotation_xyzw: [0.7071067811865475, 0.7071067811865476, 0.0, 0.0]
    axis_in_sensor: [0.0, 0.0, 1.0]
    min_range_m: 0.1
    max_range_m: 150.0
""",
        encoding="utf-8",
    )
    (root / "events.yaml").write_text(
        """
schema_id: ros2-uav-slam-events/1.0.0
clock_domain: acquisition
events:
  - {time_ns: 1000000000, type: estimation_start, interval_id: 0}
  - {time_ns: 2000000000, type: estimation_stop, interval_id: 0}
""",
        encoding="utf-8",
    )
    bag = root / "bag"
    bag.mkdir()
    (bag / "metadata.yaml").write_text(
        "rosbag2_bagfile_information:\n  version: 5\n  storage_identifier: mcap\n",
        encoding="utf-8",
    )
    return root


def test_load_native_package(sample_manifest_yaml: Path):
    pkg = load_native_package(sample_manifest_yaml)
    assert pkg.manifest["schema_id"] == DATASET_SCHEMA
    assert pkg.sensor_by_id("cam0") is not None


def test_build_streams_sensor_selection(sample_manifest_yaml: Path):
    pkg = load_native_package(sample_manifest_yaml)
    streams = build_streams_from_native(
        pkg,
        {
            "monocular_camera": "cam0",
            "camera_calibration": "cam0_info",
            "imu_attitude": "ahrs0",
            "downward_range": "range0",
        },
    )
    assert streams["monocular_camera"].bag_topic == "/cam/image"
    assert streams["imu_attitude"].remaps_to == "/EKFslam/imu"


def test_v1_extrinsics_match_uav_mount(sample_manifest_yaml: Path):
    pkg = load_native_package(sample_manifest_yaml)
    sc = pkg.calibration["sensors"]["cam0"]
    params = extrinsics_from_v1_camera(sc)
    assert verify_mono_cam_params(params) == []
    intr = intrinsics_from_v1_camera(sc)
    assert intr.width == 480 and intr.height == 270


def test_parse_events_yaml_ns(sample_manifest_yaml: Path):
    marks = parse_events_yaml(sample_manifest_yaml / "events.yaml")
    assert marks.start_slam_acq_s == pytest.approx(1.0)
    assert marks.stop_slam_acq_s == pytest.approx(2.0)