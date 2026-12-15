"""Standalone forcing, staged response and launch configuration checks."""

from dataclasses import replace
import json
from math import dist, exp, isclose, pi
from pathlib import Path
from statistics import fmean, pvariance
from unittest.mock import patch

import pytest

from webot_package import mission_runner
from webot_package.environmental_disturbance import (
    Environment, Forcing, Gust, LATTICE_S, ZERO, parse_environment,
)
from webot_package.environmental_wind import CALM, disturbance_path
from webot_package.fixed_wing_disturbance import (
    DEFAULT_RESPONSE, ResponseState, advance_response, parse_response, response_path,
)
from webot_package.fixed_wing_model import Command, Config, EnvelopeError, step, step_disturbed, trim_state

ROOT = Path(__file__).resolve().parents[3]
DOCS = ROOT / "docs"


def load(name, seed=None):
    return parse_environment(disturbance_path(name).read_bytes(), seed)


def response():
    return parse_response(response_path(DEFAULT_RESPONSE).read_bytes())


def test_gust_endpoints_direction_addition_and_c1():
    gust = Gust("g", 2, (.8,0,.6), 2, 1, 3)
    boundaries = (2,4,5,8)
    assert [gust.at(t) for t in (0,*boundaries,9)] == [ZERO,ZERO,gust.peak_enu_mps,gust.peak_enu_mps,ZERO,ZERO]
    assert gust.at(3) == pytest.approx((.4,0,.3))
    for t in boundaries:
        assert dist(gust.at(t-1e-5), gust.at(t+1e-5))/(2e-5) < 1e-5
    timeline = Environment(2,"test",CALM,42,(gust,gust)).timeline(10)
    assert timeline.at(4).total == (1.6,0,1.2)


def test_seeded_lattice_statistics_replay_and_interpolation():
    env = Environment(2,"test",CALM,123,(),(.4,.8,.2),(.2,.5,.1))
    a = env.timeline(4000)
    assert a.nodes == env.timeline(4000).nodes
    b = replace(env,seed=124).timeline(5)
    assert a.nodes[:len(b.nodes)] != b.nodes
    for axis,x in enumerate(zip(*a.nodes)):
        center = fmean(x)
        variance = pvariance(x)
        corr = fmean((u-center)*(v-center) for u,v in zip(x,x[1:]))/variance
        assert abs(center) < .025
        assert variance == pytest.approx(env.sigma[axis]**2,rel=.07)
        assert corr == pytest.approx(exp(-LATTICE_S/env.correlation_s[axis]),abs=.012)
    assert a.at(.025).turbulence == pytest.approx(tuple((x+y)/2 for x,y in zip(a.nodes[0],a.nodes[1])))
    assert a.at(.025) == a.at(.025)


def test_response_direction_limits_and_decay():
    cfg = response()
    forcing = Forcing(ZERO,(0,1,1),ZERO)
    east,_ = advance_response(cfg,ResponseState(),forcing,0,1)
    assert east.bank_bias > 0 and east.path_bias > 0
    north,_ = advance_response(cfg,ResponseState(),forcing,pi/2,1)
    assert abs(north.bank_bias) < 1e-12
    aggressive,saturation = advance_response(cfg,east,Forcing(ZERO,(100.,100.,100.),ZERO),0,.008)
    assert "bank_bias" in saturation
    assert aggressive.bank_bias-east.bank_bias <= cfg.attitude_rate_rad_s*.008+1e-12
    decayed,_ = advance_response(cfg,east,Forcing(ZERO,ZERO,ZERO),0,20)
    assert decayed.bank_bias == pytest.approx(0,abs=1e-12)
    assert advance_response(None,east,forcing,0,1) == (east,())


def test_disturbed_midpoint_consistency_and_rejected_step():
    cfg = Config()
    nominal = trim_state(cfg,position=(0,0,45),airspeed=15,air_course=0)
    command = Command(15,0,0)
    zero = Environment(2,"zero",CALM,0).timeline(1)
    actual,_,_ = step_disturbed(cfg,nominal,command,zero,response(),ResponseState(),16)
    assert actual == step(cfg,nominal,command)
    timeline = Environment(2,"gust",CALM,0,(Gust("g",0,(1,0,0),.01,1,1),)).timeline(2)
    state = replace(nominal,time_s=.1)
    snap,_,diagnostic = step_disturbed(cfg,state,command,timeline,None,ResponseState(),16)
    assert snap.state.position[0] == pytest.approx(16*.008)
    assert diagnostic["actual_airspeed_mps"] == 15
    assert tuple(a+b for a,b in zip(diagnostic["air_velocity_enu_mps"],diagnostic["wind_enu_mps"])) == snap.ground_velocity
    frozen = timeline.at(.104)
    with pytest.raises(EnvelopeError,match="disturbance_air_envelope"):
        step_disturbed(cfg,state,command,timeline,response(),ResponseState(),14)
    assert timeline.at(.104) == frozen
    f = step_disturbed(cfg,state,command,timeline,response(),ResponseState(),16)
    assert f == step_disturbed(cfg,state,command,timeline,response(),ResponseState(),16)
    assert 15 < f[0].ground_velocity[0] < 16


def test_profiles_strict_schema_and_override():
    assert not load("fw-wind-w2").fluctuates
    for name,peak in (("light",.5),("moderate",1),("demanding",1.5)):
        e = load("fw-disturbance-"+name)
        overridden = load("fw-disturbance-"+name,123)
        assert e.seed == 42 and overridden.seed == 123 and e.gusts == overridden.gusts
        assert isclose(dist(e.gusts[0].peak_enu_mps,ZERO),peak)
    payload = json.loads((DOCS/"vslam-fw-a3c/custom-disturbance.json").read_text())
    payload["turbulence"]["correlation_time_enu_s"][1] = 0
    with pytest.raises(ValueError,match="correlation"):
        parse_environment(json.dumps(payload))
    with pytest.raises(ValueError,match="V2"):
        load("fw-wind-w2",123)
    with pytest.raises(ValueError,match="duplicate"):
        parse_environment(b'{"version":2,"id":"one","id":"two"}')


def test_dry_run_profile_override_and_ablation(tmp_path,capsys):
    args = ["--mission",str(DOCS/"vslam-mission-a4c/north-authority.mission.json"),
            "--profile",str(DOCS/"contracts/examples/fw-forward.profile.json"),
            "--log",str(tmp_path/"out.jsonl"),"--disturbance",
            str(DOCS/"vslam-fw-a3c/custom-disturbance.json"),"--disturbance-seed","7","--dry-run"]
    with patch("subprocess.Popen") as launch:
        assert mission_runner.main(args) == 0
        launch.assert_not_called()
    manifest = json.loads(capsys.readouterr().out)
    assert manifest["resolved"]["disturbance"]["effective_seed"] == 7
    assert manifest["resolved"]["disturbance_response"]["id"] == DEFAULT_RESPONSE
    assert manifest["inputs"]["disturbance_response"]["sha256"] == manifest["resolved"]["disturbance_response"]["sha256"]
    assert mission_runner.main(args+["--disturbance-response","disabled"]) == 0
    assert not json.loads(capsys.readouterr().out)["resolved"]["disturbance_response"]["enabled"]
    args[3] = str(DOCS/"vslam-mission-a4d/h3.profile.json")
    with pytest.raises(SystemExit):
        mission_runner.main(args)
    assert "requires the fixed-wing" in capsys.readouterr().err
