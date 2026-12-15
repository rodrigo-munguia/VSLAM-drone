from math import cos, radians, sin, sqrt
from statistics import fmean, pstdev
from unittest.mock import Mock

import pytest

from webot_package.imu_errors import ImuErrors
from webot_package.slam_payload import Pose
from webot_package.slam_sensor_config import parse_imu, resolve_sensors
from webot_package.slam_sensors_webots import SensorRecorder, ideal_inertial, laser_status

ZERO = (0, 0, 0)
IDEAL = {"gyro": ZERO, "accel": (0, 0, 9.81)}


def errors(profile=None, seed=None, dt=.008):
    metadata, _ = resolve_sensors("slam-sensors-inertial-only", profile, seed, render=False)
    imu = metadata["imu"]
    return ImuErrors(imu["seed"], **parse_imu(imu["profile"]), period_s=dt), imu


def test_nominal_default_ideal_and_seed():
    default, meta = errors()
    assert meta["id"] == "imu-mems-nominal" and meta["selection"] == "default"
    assert meta["seed"] == 42
    assert default.channels["gyro"].initial_sigma[0] == pytest.approx(radians(.2))
    assert default.channels["gyro"].white_density[0]/sqrt(.008) == pytest.approx(.002795085)
    assert default.channels["accel"].white_density[0]/sqrt(.008) == pytest.approx(.02236068)
    explicit, _ = errors("imu-mems-nominal")
    other, _ = errors(seed=123)
    ideal, _ = errors("imu-ideal")
    assert default.initial_bias == explicit.initial_bias != other.initial_bias
    for i in range(1, 51):
        assert default.acquire(i*.008, IDEAL) == explicit.acquire(i*.008, IDEAL)
        assert ideal.acquire(i*.008, IDEAL)[0] == IDEAL


@pytest.mark.parametrize("dt", [.008, .032])
def test_noise_and_walk_statistics_and_closure(dt):
    process, _ = errors(dt=dt)
    previous = process.initial_bias
    samples, walks = [], []
    for i in range(1, 18001):
        values, truth = process.acquire(i*dt, IDEAL)
        for name in IDEAL:
            assert values[name] == pytest.approx(tuple(sum(x) for x in zip(IDEAL[name], truth[name]["bias"], truth[name]["white"])), abs=2e-15)
        samples.append(truth["gyro"]["white"])
        walks.append(truth["accel"]["bias"][0] - previous["accel"][0])
        previous = {name: truth[name]["bias"] for name in IDEAL}
    expected = .00025/sqrt(dt)
    for axis in zip(*samples):
        assert abs(fmean(axis)) < .03*expected
        assert pstdev(axis) == pytest.approx(expected, rel=.035)
        assert abs(fmean(a*b for a,b in zip(axis, axis[1:]))) < .035*expected**2
    assert abs(fmean(a*b for a,b,_ in samples)) < .035*expected**2
    assert pstdev(walks) == pytest.approx(.0003*sqrt(dt), rel=.035)


def test_invalid_slot_advances_but_duplicate_and_bad_inputs_do_not():
    a, _ = errors()
    b, _ = errors()
    assert a.acquire(.008, None)[0] == {}
    b.acquire(.008, IDEAL)
    with pytest.raises(ValueError):
        a.acquire(.008, IDEAL)
    with pytest.raises(ValueError):
        a.acquire(.012, {"gyro": (0,0,float("nan")), "accel": ZERO})
    assert a.acquire(.016, IDEAL) == b.acquire(.016, IDEAL)


def test_centered_rate_and_specific_force_from_inertial_origin():
    dt = .008
    w = .8
    def pose(t):
        return Pose((t*t, 3*t, -.5*9.81*t*t), (0,0,sin(w*t/2),cos(w*t/2)))
    result = ideal_inertial(pose(-dt), pose(0), pose(dt), dt, 9.81)
    assert result["gyro"] == pytest.approx((0,0,w), abs=1e-12)
    assert result["accel"] == pytest.approx((2,0,0), abs=1e-10)
    tilted = Pose(quaternion_xyzw=(sin(.3),0,0,cos(.3)))
    assert ideal_inertial(tilted, tilted, tilted, dt, 9.81)["accel"] == pytest.approx(
        (0,9.81*sin(.6),9.81*cos(.6)))


def test_configuration_render_disabled_and_sampling():
    with pytest.raises(ValueError, match="requires rendering"):
        resolve_sensors("slam-sensors-default", render=False)
    with pytest.raises(ValueError, match="enabled raw IMU"):
        resolve_sensors("slam-sensors-ahrs-range", "imu-ideal")
    with pytest.raises(ValueError, match="lattice"):
        resolve_sensors("slam-sensors-default", step_ms=16)
    with pytest.raises(ValueError, match="unsigned"):
        errors(seed=-1)
    assert [laser_status(v) for v in (.03,.1,100,150,float("nan"))] == [
        "below_minimum","valid","valid","no_hit_or_at_limit","invalid"]


def test_recorder_schedule_and_delayed_pose_association():
    metadata, _ = resolve_sensors("slam-sensors-inertial-only", render=False)
    settings = metadata["configuration"]
    settings["imu"]["sampling_period_ms"] = 16
    supervisor = Mock()
    supervisor.getDevice.return_value.getQuaternion.return_value = (0,0,0,1)
    recorder = SensorRecorder(supervisor, settings, metadata, parse_imu(metadata["imu"]["profile"]), 8, 9.81)
    rows = [{"tick": tick, "payload": {"actual": {"ahrs": {
        "position_m": (tick*.12,0,0), "quaternion_xyzw": (0,0,0,1)}}}} for tick in range(8)]
    for row in rows:
        recorder.read(row)
    assert [i for i,r in enumerate(rows) if "imu" in r.get("sensors",{})] == [3,5,7]
    assert rows[3]["sensors"]["imu"]["pose_tick"] == 2
    assert rows[3]["sensors"]["imu"]["available_time_s"] == .024
    assert rows[3]["imu_truth"]["accel"]["ideal"] == pytest.approx((0,0,9.81))
    prior = recorder.errors.time_s
    recorder.read(rows[-1])
    assert recorder.errors.time_s == prior
    supervisor.getDevice.assert_called_once_with("slam_ahrs")
