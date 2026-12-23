"""Focused FW-A5b contracts on a ROS Jazzy overlay."""

import json
from math import inf, isnan
from threading import Event

import pytest

from webot_package.payload_ros import FRAMES, NAV_TOPICS, Messages, calibration, provenance, stream, TOPICS
from webot_package.slam_payload_config import resolve_payload
from webot_package.slam_sensor_config import resolve_sensors
from dataclasses import asdict


@pytest.fixture
def converter(tmp_path):
    pytest.importorskip("sensor_msgs.msg")
    sensors, _ = resolve_sensors("slam-sensors-default")
    sensors.update(image_directory=str(tmp_path), effective_sampling_period_ms={"imu": 8})
    config, _, _ = resolve_payload("slam-rigid")
    return Messages({"sensors": sensors, "payload": {"configuration": asdict(config)}})


def test_camera_and_calibration(converter, tmp_path):
    from PIL import Image

    Image.new("RGB", (400,240), (42, 10, 3)).save(tmp_path/"frame.png")
    sample = {"valid": True, "measurement_time_s": .032, "file": "frame.png"}
    ((_, info), (_, image)) = converter.convert("camera", sample)
    assert info.header == image.header
    assert info.header.stamp.nanosec == 32_000_000
    assert info.k[2] == 199.5 and info.k[5] == 119.5
    assert list(info.d) == [0]*5
    assert image.header.frame_id == FRAMES["camera"]
    assert image.encoding == "rgb8" and image.step == 1200
    assert image.data[:3].tolist() == [42,10,3]
    bad = calibration({"width": 390, "height": 200, "horizontal_fov_rad": 1.3})
    assert bad["k"][2] == 194.5 and bad["k"][0] != info.k[0]


def test_ahrs_and_delayed_raw_imu(converter):
    sample = {"valid": True, "measurement_time_s": .008, "available_time_s": .016}
    ahrs = dict(converter.convert("ahrs", dict(sample, quaternion_xyzw=[0,0,0,1])))["ahrs"]
    imu = dict(converter.convert("imu", dict(sample, gyro_rad_s=[1,2,3],
                                             specific_force_mps2=[4,5,6])))["imu"]
    assert ahrs.orientation.w == 1
    assert ahrs.angular_velocity_covariance[0] == ahrs.linear_acceleration_covariance[0] == -1
    assert imu.header.frame_id != ahrs.header.frame_id
    assert imu.header.stamp.nanosec == 8_000_000
    assert imu.orientation_covariance[0] == -1
    assert imu.angular_velocity.y == 2 and imu.linear_acceleration.z == 6
    assert imu.angular_velocity_covariance[4] == pytest.approx(.00025**2/.008)


@pytest.mark.parametrize("status,expected", [("valid", 10.5), ("no_hit_or_at_limit", inf),
                                             ("below_minimum", -inf), ("invalid", None)])
def test_laser(converter, status, expected):
    message = dict(converter.convert("laser", {"valid": status == "valid", "status": status,
                                              "range_m": 10.5, "measurement_time_s": .04}))["laser"]
    assert isnan(message.range) if expected is None else message.range == expected
    assert message.field_of_view == 0
    assert message.header.frame_id == FRAMES["laser"]


def test_truth_and_static_have_separate_ownership(converter):
    pose = {"position_m":[10,20,30], "quaternion_xyzw":[0,0,0,1]}
    actual = {key: pose for key in ("payload","ahrs","laser","camera","pivot")}
    row = {"tick":0, "webots_time_s":0, "payload":{"actual":actual},
           "webots_position":[1,2,3], "webots_orientation":[1,0,0,0,1,0,0,0,1]}
    messages = dict(converter.tick(row))
    assert messages["truth/aircraft"].pose.position.x == 1
    assert messages["truth/imu"].pose.position.x == 10
    transforms = messages["static"].transforms
    assert {t.child_frame_id for t in transforms} == {FRAMES[key] for key in ("camera","imu","ahrs","laser")}
    assert all(t.header.frame_id == FRAMES["payload"] for t in transforms)
    assert transforms[0].transform.translation.x == .1


def test_trace_drain_rejects_partial_record(tmp_path):
    finished = Event()
    finished.set()
    trace = tmp_path/"trace.jsonl"
    row = {"tick":0,"payload":{}}
    trace.write_text(json.dumps(row)+"\n"+"{")
    records = stream(trace,finished)
    assert next(records) == row
    with pytest.raises(ValueError, match="incomplete final"):
        next(records)


def test_navigation_split_topics(converter):
    sample = {"valid": True, "measurement_time_s": .032, "position_m": [1.5, -2.5, 300.25], "frame_id": "odom"}
    out = list(converter.convert("navigation", sample))
    assert [k for k, _ in out] == ["nav_xy", "nav_alt"]
    xy, alt = (m for _, m in out)
    assert xy.header == alt.header and xy.header.frame_id == "odom"
    assert xy.header.stamp.nanosec == 32_000_000
    assert (xy.point.x, xy.point.y, xy.point.z) == (1.5, -2.5, 0)
    assert (alt.point.x, alt.point.y, alt.point.z) == (0, 0, 300.25)
    assert set(NAV_TOPICS) == {"nav_xy", "nav_alt"} and not set(NAV_TOPICS) & set(TOPICS)


def test_navigation_via_tick_and_provenance(converter, tmp_path):
    row = {"tick": 4, "webots_time_s": .032, "webots_position": [0, 0, 0], "webots_orientation": [1,0,0,0,1,0,0,0,1],
           "payload": {"actual": {key: {"position_m": [0,0,0], "quaternion_xyzw": [0,0,0,1]}
                                  for key in ("payload","ahrs","laser","camera","pivot")}},
           "sensors": {"navigation": {"valid": True, "measurement_time_s": .032, "frame_id": "map",
                                      "position_m": [1, 2, 3]}}}
    keys = [k for k, _ in converter.tick(row)]
    assert keys[-2:] == ["nav_xy", "nav_alt"]
    native = {"sensors": {"configuration": {"camera": {"enabled": False}}}}
    assert "navigation_topics" not in provenance(native)
    native["sensors"]["configuration"]["navigation"] = {"enabled": True}
    assert provenance(native)["navigation_topics"] == NAV_TOPICS
