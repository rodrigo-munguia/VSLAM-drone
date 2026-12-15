"""Deterministic fixed-wing wind composition, envelope, and launcher checks."""

import json
from math import asin, degrees, pi, radians
from pathlib import Path

import pytest

from webot_package import fixed_wing_webots, mission_runner
from webot_package.environmental_wind import CALM, ConstantWind, parse_disturbance, wind_triangle
from webot_package.fixed_wing_guidance import wind_bank
from webot_package.fixed_wing_mission import WORLD_ROOT, load_run
from webot_package.fixed_wing_model import Command, Config, EnvelopeError, State, observe, step, trim_state

ROOT = Path(__file__).resolve().parents[3]
DOCS = ROOT / "docs"
STRAIGHT = DOCS / "vslam-mission-a4c/north-authority.mission.json"
ORBIT = DOCS / "vslam-mission-a4a/left65.mission.json"
PROFILE = DOCS / "contracts/examples/fw-forward.profile.json"
WORLD = WORLD_ROOT / "earth_aerial.wbt"


@pytest.mark.parametrize(("vector", "ground", "crab"), [
    ((-4, 0, 0), 11, 0), ((4, 0, 0), 19, 0), ((0, 4, 0), 209**.5, -asin(4/15)),
    ((2, -4, 0), 2+209**.5, asin(4/15)),
])
def test_triangle_and_exact_trim_propagation(vector, ground, crab):
    cfg = Config()
    wind = ConstantWind(vector)
    triangle = wind_triangle(wind, 15, (1, 0))
    assert triangle.ground_speed_mps == pytest.approx(ground)
    assert triangle.crab_rad == pytest.approx(crab)
    state = trim_state(cfg, position=(2, 3, 45), airspeed=15, air_course=triangle.air_course_rad)
    command = Command(15, 0, 0)
    original = state
    for _ in range(125):
        snapshot = step(cfg, state, command, wind=wind)
        state = snapshot.state
    assert state.position == pytest.approx((2+ground, 3, 45))
    assert snapshot.ground_velocity == pytest.approx((ground, 0, 0))
    calm = observe(cfg, state, command)
    assert tuple(a+b for a,b in zip(calm.ground_velocity, vector)) == snapshot.ground_velocity
    assert calm.orientation == snapshot.orientation
    assert calm.stall_ratio == snapshot.stall_ratio
    assert state.airspeed == 15
    replay = original
    for _ in range(125):
        replay = step(cfg, replay, command, wind=wind).state
    assert replay == state


def test_exact_calm_and_unchanged_air_envelope():
    cfg = Config()
    state = trim_state(cfg, position=(0, 0, 45), airspeed=15, air_course=pi/2)
    command = Command(15, radians(10), 0)
    assert step(cfg, state, command) == step(cfg, state, command, wind=CALM)
    assert observe(cfg, state, command) == observe(cfg, state, command, wind=CALM)
    invalid = State(state.position, 9, 0, 0, 0, 0, 0)
    with pytest.raises(EnvelopeError):
        step(cfg, invalid, command, wind=ConstantWind((6, 0, 0)))


@pytest.mark.parametrize(("vector", "reason"), [((0,15,0),"crosswind"),((-15,0,0),"ground_progress")])
def test_wind_triangle_rejection(vector, reason):
    with pytest.raises(ValueError, match=reason):
        wind_triangle(ConstantWind(vector), 15, (1, 0))


@pytest.mark.parametrize("vector", [[0,0,1], [0,float("inf"),0], [True,0,0], [0,0]])
def test_disturbance_validation(vector):
    with pytest.raises(ValueError):
        parse_disturbance(json.dumps({"version":1,"id":"bad","mean_wind_enu_mps":vector}))
    with pytest.raises(ValueError, match="version"):
        parse_disturbance('{"version":2,"id":"test","mean_wind_enu_mps":[0,0,0]}')


def test_preflight_wind_bank_and_initialization():
    wind = ConstantWind((4,0,0))
    run = load_run(ORBIT, PROFILE, WORLD, Config(), wind=wind)
    assert run.plan.minimum_ground_speed_mps == pytest.approx(11)
    assert degrees(run.initial.tracking.snapshot.state.bank) == pytest.approx(-29.52438288)
    assert run.initial.tracking.snapshot.ground_velocity == pytest.approx((19,0,0))
    assert wind_bank(1/65, wind_triangle(wind, 15, (1,0))) == run.initial.tracking.snapshot.state.bank
    twenty = DOCS / "vslam-mission-a3b/fw-20.profile.json"
    with pytest.raises(ValueError, match="wind_turn_infeasible"):
        load_run(ORBIT, twenty, WORLD, Config(), wind=wind)
    with pytest.raises(ValueError, match="wind_requires_level_path"):
        load_run(DOCS/"vslam-mission-a3b/altitude.mission.json", PROFILE, WORLD, Config(), wind=wind)


def test_launcher_manifest_dry_run_and_multirotor_rejection(tmp_path, capsys):
    log = tmp_path / "native.jsonl"
    args = ["--mission", str(STRAIGHT), "--profile", str(PROFILE), "--log", str(log),
            "--disturbance", "fw-wind-w2", "--dry-run"]
    assert mission_runner.main(args) == 0
    manifest = json.loads(capsys.readouterr().out)
    assert manifest["inputs"]["disturbance"]["sha256"] == manifest["resolved"]["disturbance"]["sha256"]
    assert manifest["resolved"]["disturbance"]["mean_wind_enu_mps"] == [4,0,0]
    assert not log.exists()
    args[3] = str(DOCS/"vslam-mission-a4d/h3.profile.json")
    with pytest.raises(SystemExit) as error:
        mission_runner.main(args)
    assert error.value.code == 2 and "requires the fixed-wing" in capsys.readouterr().err
    with pytest.raises(SystemExit):
        fixed_wing_webots.main(["--log", str(log), "--disturbance", "fw-wind-w2"])
