from math import cos, radians, sin, sqrt
from statistics import fmean, pstdev
from unittest.mock import Mock

import copy

import pytest

from webot_package.imu_errors import ImuErrors
from webot_package.nav_errors import NavigationErrors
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


def nav_recorder(profile="slam-sensors-nav", **changes):
    metadata, _ = resolve_sensors(profile)
    settings = metadata["configuration"]
    settings["camera"]["enabled"] = settings["laser"]["enabled"] = False
    settings["navigation"].update(changes)
    supervisor = Mock()
    supervisor.getDevice.return_value.getQuaternion.return_value = (0, 0, 0, 1)
    channels = parse_imu(metadata["imu"]["profile"])
    return SensorRecorder(supervisor, settings, metadata, channels, 8, 9.81), supervisor


def moving_rows(count, z0=100.):
    return [{"tick": t, "webots_position": (t*.1, 2., z0 + 5), "payload": {"actual": {"ahrs": {
        "position_m": (t*.5, -t*.25, z0 + t*.01), "quaternion_xyzw": (0, 0, 0, 1)}}}} for t in range(count)]


def run(recorder, rows):
    for row in rows:
        recorder.read(row)
    return rows


def test_navigation_default_off_and_optional_key():
    for name in ("slam-sensors-default", "slam-sensors-ahrs-range", "slam-sensors-inertial-only"):
        metadata, _ = resolve_sensors(name)
        assert "navigation" not in metadata["configuration"]
    on, _ = resolve_sensors("slam-sensors-nav")
    assert on["configuration"]["navigation"] == {
        "enabled": True, "sampling_period_ms": 32, "seed": 7, "sigma_xy_m": .5, "sigma_z_m": .05,
        "reference": "payload_ahrs", "frame_id": "odom"}
    assert resolve_sensors("slam-sensors-nav-zero")[0]["configuration"]["navigation"]["sigma_xy_m"] == 0
    metadata, _ = resolve_sensors("slam-sensors-default")
    metadata["configuration"]["camera"]["enabled"] = metadata["configuration"]["laser"]["enabled"] = False
    supervisor = Mock()
    supervisor.getDevice.return_value.getQuaternion.return_value = (0, 0, 0, 1)
    recorder = SensorRecorder(supervisor, metadata["configuration"], metadata,
                              parse_imu(metadata["imu"]["profile"]), 8, 9.81)
    assert recorder.navigation is None
    rows = run(recorder, moving_rows(10))
    assert not any("navigation" in r.get("sensors", {}) or "navigation_truth" in r for r in rows)


@pytest.mark.parametrize("change", [
    {"enabled": 1}, {"sampling_period_ms": 12}, {"sampling_period_ms": 0}, {"seed": -1}, {"seed": 2**64},
    {"seed": True}, {"sigma_xy_m": -1}, {"sigma_z_m": float("nan")}, {"sigma_xy_m": float("inf")},
    {"reference": "world"}, {"frame_id": ""}, {"frame_id": 3}, {"extra": 1}])
def test_navigation_validation(tmp_path, change):
    import json
    from importlib.resources import files
    data = json.loads(files("webot_package").joinpath("payload_resources/sensors/slam-sensors-nav.json").read_text())
    data["navigation"].update(change)
    path = tmp_path / "sensors.json"
    path.write_text(json.dumps(data))
    with pytest.raises(ValueError):
        resolve_sensors(str(path))


def test_navigation_noise_free_exact_recovery_moving():
    recorder, supervisor = nav_recorder("slam-sensors-nav-zero")
    rows = run(recorder, moving_rows(70))
    supervisor.getDevice.assert_any_call("slam_ahrs")
    names = [c.args[0] for c in supervisor.getDevice.call_args_list]
    assert not any("nav" in n for n in names)
    assert [i for i, r in enumerate(rows) if "navigation" in r.get("sensors", {})] == list(range(4, 70, 4))
    for i in (32, 64):
        nav = rows[i]["sensors"]["navigation"]
        assert nav["position_m"] == rows[i]["payload"]["actual"]["ahrs"]["position_m"]
        assert rows[i]["navigation_truth"]["reference_m"] == nav["position_m"]
        assert nav["valid"] and nav["frame_id"] == "odom" and nav["reference"] == "payload_ahrs"
        assert nav["pose_tick"] == i and nav["frame"] == "N"
    assert rows[4]["sensors"]["navigation"]["sequence"] == 0
    assert rows[64]["sensors"]["navigation"]["sequence"] == 15
    assert rows[32]["sensors"]["navigation"]["measurement_time_s"] == pytest.approx(.256)


def test_navigation_absolute_altitude_and_reference_selection():
    recorder, _ = nav_recorder("slam-sensors-nav-zero")
    row = run(recorder, moving_rows(33, z0=1234.5))[32]
    assert row["sensors"]["navigation"]["position_m"][2] == pytest.approx(1234.5 + .32)
    recorder, _ = nav_recorder("slam-sensors-nav-zero", reference="aircraft_body")
    row = run(recorder, moving_rows(33, z0=1234.5))[32]
    assert row["sensors"]["navigation"]["position_m"] == pytest.approx((3.2, 2., 1239.5))


def test_navigation_schedule_independent_period_and_tick_zero():
    recorder, _ = nav_recorder(sampling_period_ms=16)
    rows = run(recorder, moving_rows(40))
    assert [i for i, r in enumerate(rows) if "navigation" in r.get("sensors", {})] == list(range(2, 40, 2))
    assert "navigation" not in rows[0].get("sensors", {})


def test_navigation_seed_reproducibility_and_noise_values():
    def sequence(seed):
        recorder, _ = nav_recorder(seed=seed)
        rows = run(recorder, moving_rows(129))
        assert sum("navigation" in r.get("sensors", {}) for r in rows) == 32
        return [r["sensors"]["navigation"]["position_m"] for r in rows if "navigation" in r.get("sensors", {})]
    a, b, c = sequence(7), sequence(7), sequence(8)
    assert a == b != c
    recorder, _ = nav_recorder()
    row = run(recorder, moving_rows(33))[32]
    assert row["sensors"]["navigation"]["measurement_time_s"] == pytest.approx(.256)
    truth = row["navigation_truth"]
    for m, r, e in zip(row["sensors"]["navigation"]["position_m"], truth["reference_m"], truth["error_m"]):
        assert m == r + e
    assert row["sensors"]["navigation"]["sigma_xy_m"] == .5 and row["sensors"]["navigation"]["seed"] == 7


def test_navigation_statistics_and_axis_scales():
    process = NavigationErrors(3, .5, .05)
    errors_ = [process.acquire(i*.032, (0, 0, 0))[1]["error_m"] for i in range(1, 6001)]
    xs, ys, zs = zip(*errors_)
    assert pstdev(xs) == pytest.approx(.5, rel=.05) and pstdev(ys) == pytest.approx(.5, rel=.05)
    assert pstdev(zs) == pytest.approx(.05, rel=.05)
    assert abs(fmean(xs)) < .03 and abs(fmean(zs)) < .003
    assert abs(fmean(x*y for x, y in zip(xs, ys))) < .02 and abs(fmean(x*z for x, z in zip(xs, zs))) < .003


def test_navigation_does_not_touch_imu_streams():
    plain, _ = nav_recorder("slam-sensors-nav-zero", enabled=False)
    nav, _ = nav_recorder("slam-sensors-nav")
    assert plain.navigation is None
    a, b = run(plain, moving_rows(70)), run(nav, moving_rows(70))
    imu_a = [r["sensors"]["imu"] for r in a if "imu" in r.get("sensors", {})]
    imu_b = [r["sensors"]["imu"] for r in b if "imu" in r.get("sensors", {})]
    assert imu_a and imu_a == imu_b
    assert [r.get("imu_truth") for r in a] == [r.get("imu_truth") for r in b]
    imu, _ = errors()
    navigation = NavigationErrors(42, 1., 1.)
    assert not set(map(id, navigation.streams.values())) & set(map(id, imu.streams.values()))
    before = copy.deepcopy(imu.streams[("gyro", "white")].getstate())
    navigation.acquire(.032, (0, 0, 0))
    assert imu.streams[("gyro", "white")].getstate() == before
    assert imu.acquire(.008, IDEAL) == errors()[0].acquire(.008, IDEAL)


def test_navigation_errors_input_validation():
    process = NavigationErrors(1, 0, 0)
    assert process.acquire(.032, (1, 2, 3))[0] == (1, 2, 3)
    for bad in ((1, 2), (1, 2, float("nan")), (float("inf"), 0, 0), None):
        with pytest.raises(ValueError):
            process.acquire(.064, bad)
    with pytest.raises(ValueError):
        process.acquire(.032, (1, 2, 3))
    with pytest.raises(ValueError):
        NavigationErrors(1, -1, 0)
    with pytest.raises(ValueError):
        NavigationErrors(1, 0, float("nan"))
    nxt = NavigationErrors(5, .5, .05)
    twin = NavigationErrors(5, .5, .05)
    with pytest.raises(ValueError):
        nxt.acquire(.032, (0, 0, float("nan")))
    assert nxt.acquire(.032, (0, 0, 0)) == twin.acquire(.032, (0, 0, 0))
