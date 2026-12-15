from dataclasses import replace
import json
from math import cos, degrees, dist, pi, radians, sin, sqrt

import pytest

from webot_package.slam_payload import (
    AircraftPose, APPROXIMATE, FIXED, FOLLOW, IDEAL, IDENTITY, MountConfig,
    PayloadConfig, Pose, initialize, observe, rotate, rotation_distance, step,
)
from webot_package.slam_payload_config import load_payload, load_sensor_assembly


def rotation(axis, angle):
    return tuple(sin(angle / 2) if i == axis else 0.0 for i in range(3)) + (cos(angle / 2),)


def aircraft(t, roll=0, pitch=0, yaw=0, position=(0, 0, 0)):
    pose = Pose(position, rotation(2, yaw))
    for axis, angle in ((1, pitch), (0, roll)):
        pose = pose.compose(Pose(quaternion_xyzw=rotation(axis, angle)))
    return AircraftPose(t, pose)


def config(mode, **changes):
    base = load_payload("slam-rigid")
    return replace(base, mount=MountConfig(mode, Pose(), **changes))


def close_pose(a, b):
    assert dist(a.position_m, b.position_m) < 1e-11
    assert rotation_distance(a.quaternion_xyzw, b.quaternion_xyzw) < 1e-11


def test_default_identity_and_optical_geometry():
    assembly = load_sensor_assembly("slam-default")
    assert assembly.range_initializer_compatible
    state = initialize(config("rigid"), aircraft(0))
    snap = observe(state)
    assert observe(state) is snap
    assert snap.pivot == snap.payload == snap.ahrs == Pose()
    assert snap.camera.position_m == snap.laser.position_m == (0.1, 0, 0)
    assert snap.beam_direction_enu == pytest.approx((0, 0, -1))
    assert rotate(snap.camera.quaternion_xyzw, (1, 0, 0)) == pytest.approx((0, -1, 0))
    assert rotate(snap.camera.quaternion_xyzw, (0, 1, 0)) == pytest.approx((-1, 0, 0))


def test_rigid_levers_and_rotation_with_nonidentity_pivot():
    base = config("rigid")
    mount = MountConfig("rigid", Pose((2, 0, 0), rotation(0, pi/2)), (0, 1, 0))
    base = replace(base, mount=mount)
    initial = initialize(base, aircraft(0))
    a = aircraft(1, yaw=pi/2, position=(10, 20, 30))
    moved = step(initial, a)
    snap = observe(moved)
    assert snap.pivot.position_m == pytest.approx((10, 22, 30))
    assert snap.payload.position_m == pytest.approx((10, 22, 31))
    assert snap.camera.position_m == pytest.approx((10, 22.1, 31))
    assert snap.beam_direction_enu == pytest.approx((-1, 0, 0), abs=1e-12)
    assert snap.ahrs.quaternion_xyzw != snap.aircraft.pose.quaternion_xyzw
    close_pose(a.pose.inverse().compose(snap.payload), initial.snapshot.payload)
    assert step(initial, a) == moved


@pytest.mark.parametrize("roll,pitch", [(0.35, 0), (0, -0.4), (0.35, -0.4)])
def test_ideal_leveling_pivot_and_internal_transforms(roll, pitch):
    base = config(IDEAL, heading_policy=FOLLOW, payload_offset_m=(1, 0, 0))
    pivot = Pose((0.5, 0, 0), rotation(2, 0.4))
    base = replace(base, mount=replace(base.mount, pivot=pivot))
    state = initialize(base, aircraft(3, roll, pitch, pi/2, (2, 3, 4)))
    s = observe(state)
    assert s.pivot.position_m == pytest.approx((2, 3 + .5*cos(pitch), 4 - .5*sin(pitch)))
    assert s.payload.position_m == pytest.approx((2, 4 + .5*cos(pitch), 4 - .5*sin(pitch)))
    assert s.payload.quaternion_xyzw == pytest.approx(rotation(2, pi/2))
    close_pose(s.ahrs.inverse().compose(s.camera), base.assembly.camera)
    close_pose(s.camera.inverse().compose(s.laser), base.assembly.camera.inverse().compose(base.assembly.laser))
    assert s.target_error_rad < 1e-12


def test_world_heading_wrap_singularity_and_explicit_fallback():
    following = config(IDEAL, heading_policy=FOLLOW)
    a = initialize(following, aircraft(0, yaw=pi-.01))
    b = step(a, aircraft(1, yaw=-pi+.01))
    assert rotation_distance(a.snapshot.payload.quaternion_xyzw, b.snapshot.payload.quaternion_xyzw) == pytest.approx(.02)
    c = step(b, aircraft(2, pitch=pi/2))
    assert c.snapshot.heading_projection_unavailable and c.heading_rad == b.heading_rad
    with pytest.raises(ValueError, match="heading projection"):
        initialize(following, aircraft(0, pitch=pi/2))
    fallback = replace(following, mount=replace(following.mount, initial_heading_fallback_rad=.3))
    assert initialize(fallback, aircraft(0, pitch=pi/2)).heading_rad == .3
    fixed = config(IDEAL, heading_policy=FIXED, world_heading_rad=.7)
    snap = initialize(fixed, aircraft(0, pitch=pi/2)).snapshot
    assert snap.payload.quaternion_xyzw == pytest.approx(rotation(2, .7))


def approximate(tau=.2, rate=10., travel=1.0, **kwargs):
    return config(APPROXIMATE, heading_policy=FOLLOW, response_time_s=tau,
                  max_relative_rate_rad_s=rate, max_relative_travel_rad=travel, **kwargs)


def test_first_order_exact_constant_target_and_residual():
    base = approximate()
    state = initialize(base, aircraft(0))
    coarse = step(state, aircraft(.2, roll=.4))
    half = step(state, aircraft(.1, roll=.4))
    fine = step(half, aircraft(.2, roll=.4))
    close_pose(coarse.snapshot.payload, fine.snapshot.payload)
    assert coarse.snapshot.target_error_rad == pytest.approx(.4 / 2.718281828459045)
    assert coarse.snapshot.relative_travel_rad == pytest.approx(.4 - .4 / 2.718281828459045)
    settled = initialize(base, aircraft(0, roll=.4))
    assert settled.snapshot.target_error_rad < 1e-12
    assert settled.snapshot.relative_rate_rad_s is None


def test_combined_axis_rate_travel_quaternion_sign_and_fixed_heading_revolution():
    base = approximate(rate=.3, travel=.25, payload_offset_m=(0, 0, .2))
    s = initialize(base, aircraft(0, roll=.6, pitch=.3))
    assert s.snapshot.travel_limited and s.snapshot.relative_travel_rad == pytest.approx(.25)
    flags = set()
    for i in range(1, 101):
        sample = aircraft(i / 100, roll=-.5 + i/100, pitch=.3*cos(i/10), yaw=i/10)
        negative = replace(sample, pose=Pose(sample.pose.position_m,
                                            tuple(-x for x in sample.pose.quaternion_xyzw)))
        nxt = step(s, sample)
        close_pose(nxt.snapshot.payload, step(s, negative).snapshot.payload)
        assert nxt == step(s, sample)
        p = nxt.snapshot
        assert p.relative_travel_rad <= .25 + 1e-12
        assert p.relative_rate_rad_s <= .3 + 1e-12
        assert dist(p.payload.position_m, p.pivot.position_m) == pytest.approx(.2)
        close_pose(p.ahrs.inverse().compose(p.camera), base.assembly.camera)
        flags.add(p.rate_limited)
        s = nxt
    assert True in flags
    fixed = load_payload("slam-stabilized-fixed-heading")
    f = initialize(fixed, aircraft(0))
    for i in range(1, 121):
        f = step(f, aircraft(i/10, yaw=i*pi/60))
        assert f.snapshot.relative_travel_rad <= radians(35) + 1e-12
        if i == 60:
            assert degrees(f.snapshot.target_error_rad) > 140
    q = f.snapshot.payload.quaternion_xyzw
    columns = [rotate(q, tuple(float(i == j) for i in range(3))) for j in range(3)]
    a, b, c = columns
    assert all(sum(x*y for x, y in zip(u, v)) == pytest.approx(int(i == j), abs=1e-12)
               for i, u in enumerate(columns) for j, v in enumerate(columns))
    assert sum(a[i]*(b[(i+1)%3]*c[(i+2)%3]-b[(i+2)%3]*c[(i+1)%3]) for i in range(3)) == pytest.approx(1)


def test_smooth_timestep_refinement_improves_lag_estimate():
    base = approximate()
    def replay(n):
        state = initialize(base, aircraft(0))
        for i in range(1, n+1):
            state = step(state, aircraft(i/n, roll=.4*i/n))
        return state.snapshot.target_error_rad
    expected = .4*.2*(1-2.718281828459045**-5)
    assert abs(replay(8)-expected) < abs(replay(4)-expected)
    assert abs(replay(32)-expected) < abs(replay(8)-expected)


def test_time_rejection_and_overflow_preserve_state():
    state = initialize(approximate(), aircraft(3))
    snap = observe(state)
    for bad in (3, 2):
        with pytest.raises(ValueError, match="increase"):
            step(state, aircraft(bad))
    for bad in (float("nan"), float("inf"), True, -1):
        with pytest.raises(ValueError):
            aircraft(bad)
    with pytest.raises(ValueError):
        Pose((0, float("inf"), 0))
    with pytest.raises(ValueError, match="unit"):
        Pose(quaternion_xyzw=(1, 1, 0, 0))
    assert observe(state) is snap
    assert step(state, aircraft(4)) == step(state, aircraft(4))


def test_named_and_relative_custom_assembly_with_compatibility_classification(tmp_path):
    names = ("slam-rigid", "slam-ideal-stabilized", "slam-stabilized", "slam-stabilized-fixed-heading")
    assert len({load_payload(name).assembly for name in names}) == 1
    assembly = dict(version=1, id="custom", reference="payload_ahrs_flu", laser_axis="+x",
                    compatibility="geometry_only",
                    camera=dict(position_m=[.1, 0, 0], quaternion_xyzw=[sqrt(.5), -sqrt(.5), 0, 0]),
                    ahrs=dict(position_m=[0, 0, 0], quaternion_xyzw=list(IDENTITY)),
                    laser=dict(position_m=[.2, 0, 0], quaternion_xyzw=list(IDENTITY)))
    source = tmp_path / "assembly.json"
    source.write_text(json.dumps(assembly))
    mount = dict(version=1, id="test-mount", sensor_assembly="./assembly.json",
                 mount=dict(mode="rigid", pivot=assembly["ahrs"], payload_offset_m=[0, 0, 0]))
    path = tmp_path / "mount.json"
    path.write_text(json.dumps(mount))
    assert not load_payload(path).assembly.range_initializer_compatible
    assembly["compatibility"] = "estimator_aligned"
    source.write_text(json.dumps(assembly))
    with pytest.raises(ValueError, match="camera center"):
        load_payload(path)
    mount["sensor_assembly"] = "./absent.json"
    path.write_text(json.dumps(mount))
    with pytest.raises(ValueError, match="cannot read"):
        load_payload(path)


@pytest.mark.parametrize("change", [
    {"response_time_s": 0}, {"response_time_s": float("nan")}, {"max_relative_rate_rad_s": -1},
    {"max_relative_travel_rad": pi/2}, {"mode": "other"}, {"heading_policy": "look_at"},
    {"heading_policy": "fixed_world"}, {"world_heading_rad": None}, {"extra": 1},
])
def test_strict_mount_json(tmp_path, change):
    mount = dict(mode="approximate_stabilized", heading_policy=FOLLOW, response_time_s=.2,
                 max_relative_rate_rad_s=1, max_relative_travel_rad=.5, payload_offset_m=[0, 0, 0],
                 pivot=dict(position_m=[0, 0, 0], quaternion_xyzw=list(IDENTITY)))
    path = tmp_path / "custom.json"
    path.write_text(json.dumps(dict(version=1, id="custom", sensor_assembly="slam-default",
                                   mount={**mount, **change})))
    with pytest.raises(ValueError):
        load_payload(path)


def test_invalid_version_duplicate_id_and_noncoincident_ahrs(tmp_path):
    path = tmp_path / "invalid.json"
    for text in ('{"version": 2, "id": "example"}', '{"version": 1, "version": 1, "id": "example"}'):
        path.write_text(text)
        with pytest.raises(ValueError):
            load_payload(path)
    assembly = load_sensor_assembly("slam-default")
    with pytest.raises(ValueError, match="coincide"):
        replace(assembly, ahrs=Pose((1, 0, 0)))
