"""Registered site validation through the native multirotor preflight."""
from dataclasses import replace
from io import StringIO
import json
from pathlib import Path
from contextlib import redirect_stdout
from unittest.mock import patch

import pytest

from webot_package import mission_runner, multirotor_site
from webot_package.mission_contract import load_mission, load_profile
from webot_package.mission_geometry import compile_mission
from webot_package.multirotor_guidance import Observation, prepare
from webot_package.multirotor_mixed import MixedGuidance, MixedPlan

DOCS = Path(__file__).resolve().parents[3] / "docs"
ZACA = DOCS / "vslam-mission-a8c"
PROFILE = ZACA / "zaca-tangent-5.profile.json"


def make_plan(mission, site):
    profile = load_profile(PROFILE)
    return prepare(mission, profile, accel_limit=4.5, tilt_limit=.436332313, gravity=9.81,
                   experimental_speed=True, experimental_headroom=True,
                   tangent_heading=True, mixed_actions=True, site=site)


def test_exact_registered_paths():
    earth_path, earth = multirotor_site.resolve_site("earth_aerial.wbt")
    path, zaca = multirotor_site.resolve_site("zaca/zaca_aerial.wbt")
    vmt_path, vmt = multirotor_site.resolve_site("vmt_benchmark/vmt_oval.wbt")
    assert multirotor_site.resolve_site(str(path)) == (path, zaca)
    assert multirotor_site.resolve_site(str(earth_path)) == (earth_path, earth)
    assert multirotor_site.resolve_site(str(vmt_path)) == (vmt_path, vmt)
    assert earth != zaca and zaca.registration == "zaca-entrance"
    assert vmt.registration == "vmt-benchmark" and vmt.cruise_z_m == (10.0, 20.0)
    for name in ("mars.wbt", "zaca_aerial.wbt", "/tmp/zaca_aerial.wbt", "zaca/../earth_aerial.wbt"):
        with pytest.raises(ValueError, match="only the audited"):
            multirotor_site.resolve_site(name)


def test_invalid_metadata_and_collision_datum(tmp_path, monkeypatch):
    world, site = multirotor_site.resolve_site("zaca/zaca_aerial.wbt")
    config = json.loads((multirotor_site.CONFIG / "zaca.json").read_text())
    config["margin_m"] = 0
    (tmp_path / "zaca.json").write_text(json.dumps(config))
    monkeypatch.setattr(multirotor_site, "CONFIG", tmp_path)
    with pytest.raises(ValueError, match="environment metadata"):
        multirotor_site.load_site(site.world)
    with pytest.raises(ValueError, match="collision triangle"):
        multirotor_site.verify_world(world, replace(site, pad_surface_z_m=-17.86))
    with pytest.raises(ValueError, match="clearance"):
        multirotor_site.verify_world(world, replace(site, cruise_z_m=(30, 75)))


def test_earth_default_full_flight_and_zaca_benchmark():
    _, earth = multirotor_site.resolve_site("earth_aerial.wbt")
    _, zaca = multirotor_site.resolve_site("zaca/zaca_aerial.wbt")
    assert earth.contains((-225, 225)) and not earth.contains((-255, -95))
    assert zaca.contains((-255, -95))
    earth_mission = load_mission(DOCS / "vslam-mission-a8b/earth-full-flight.mission.json")
    assert make_plan(earth_mission, earth).landing.end[2] == earth.touchdown_z_m
    benchmark = load_mission(ZACA / "zaca-rounded-benchmark.mission.json")
    plan = make_plan(benchmark, zaca)
    circuit = next(section for section in plan.sections if section.closed)
    assert circuit.one_lap_length == pytest.approx(448.4955592)
    with pytest.raises(ValueError, match="earth-aerial world_up registration"):
        make_plan(benchmark, earth)
    wrong_frame = replace(benchmark, frame=replace(benchmark.frame, registration=earth.registration))
    with pytest.raises(ValueError, match="tracking and braking"):
        make_plan(wrong_frame, earth)


def test_zaca_stationary_and_vertical_checks_are_local():
    _, earth = multirotor_site.resolve_site("earth_aerial.wbt")
    _, site = multirotor_site.resolve_site("zaca/zaca_aerial.wbt")
    compiled = compile_mission(load_mission(ZACA / "zaca-acceptance.mission.json"))
    stop = replace(compiled.entries[-2], position=(-255, -95, 35.0))
    boundary_only = replace(compiled, entries=(compiled.paths[0], stop))
    assert MixedPlan.from_compiled(boundary_only, 35.0, site).entries[-1] == stop
    with pytest.raises(ValueError, match="stationary position outside"):
        MixedPlan.from_compiled(boundary_only, 35.0, earth)
    with pytest.raises(ValueError, match="stationary position outside"):
        MixedPlan.from_compiled(replace(boundary_only, entries=(
            compiled.paths[0], replace(stop, position=(-310, 0, 35.0))
        )), 35.0, site)

    bad_landing = replace(compiled.entries[-1], end=(0, 0, earth.touchdown_z_m))
    with pytest.raises(ValueError, match="audited zaca-entrance pad"):
        MixedPlan.from_compiled(replace(compiled, entries=(*compiled.entries[:-1], bad_landing)), 35.0, site)


def test_zaca_lifecycle_uses_registered_ground_altitude():
    _, site = multirotor_site.resolve_site("zaca/zaca_aerial.wbt")
    mission = load_mission(ZACA / "zaca-acceptance.mission.json")
    law = MixedGuidance(make_plan(mission, site), load_profile(PROFILE), .25)

    def tick(time, z):
        law.tick(Observation(time, (0, 0, z), (0, 0, 0), (0, 0, 0), 0, True))

    for i in range(5):
        tick(i / 4, multirotor_site.EARTH_SITE.touchdown_z_m)
    assert not law.motors_armed
    for i in range(5, 10):
        tick(i / 4, site.touchdown_z_m)
    assert law.phase == "vertical_takeoff" and law.motors_armed
    law.index = len(law.plan.entries) - 1
    law.next_entry(2.25)
    tick(2.5, site.touchdown_z_m + .3)
    assert law.motors_armed and law.phase == "vertical_land"
    tick(2.75, site.touchdown_z_m + .19)
    assert not law.motors_armed and law.phase == "touchdown_settling"


def test_native_runner_resolves_zaca_dry_run_without_process(tmp_path):
    log = tmp_path / "flight.jsonl"
    stdout = StringIO()
    with redirect_stdout(stdout), patch("subprocess.Popen") as process:
        assert mission_runner.main([
            "--mission", str(ZACA / "zaca-rounded-benchmark.mission.json"),
            "--profile", str(PROFILE), "--configuration", "mc-continuous",
            "--environment", "zaca/zaca_aerial.wbt", "--log", str(log), "--dry-run",
        ]) == 0
    process.assert_not_called()
    assert not log.exists()
    manifest = json.loads(stdout.getvalue())
    assert manifest["registered_site"]["registration"] == "zaca-entrance"
    assert manifest["status"] == "preflight_only"
