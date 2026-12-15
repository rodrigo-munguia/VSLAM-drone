"""Analytical checks for the A7 offline motion analysis."""

from math import cos, pi, radians, sin, sqrt
from pathlib import Path
import sys

import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[3]/"tools/analysis"))
from characterize_mission_motion import characterize, continuous, derivatives, observation_windows, relative, rotation_vector, statistics

IDENTITY = [0,0,0,1]


def q_axis(axis, angle):
    return [*(x*sin(angle/2) for x in axis),cos(angle/2)]


def state(t, p=(0,0,45), v=(2,0,0), q=IDENTITY, phase="moving_tracking", segment="straight", tick=None):
    return {"simulation_time_s":t,"native_tick":tick,"position_enu_m":p,"velocity_enu_mps":v,
            "orientation":{"quaternion_xyzw":q},"phase":phase,"progression":{"segment_id":segment},
            "errors":{},"stationary":{"gate_valid":True}}


def test_constant_velocity_and_irregular_quadratic_velocity():
    assert derivatives([state(t) for t in (0,.1,.3)])[1]["accel_mps2"] == 0
    times = [0,.1,.23,.4]
    rows = [state(t,v=(2+3*t, t*t, -t)) for t in times]
    result = derivatives(rows)
    assert [result[i]["accel_e_mps2"] for i in (1,2)] == pytest.approx([3,3])
    assert [result[i]["accel_n_mps2"] for i in (1,2)] == pytest.approx([.2,.46])
    assert "accel_mps2" not in result[0]


def test_circle_centripetal():
    radius, rate, dt = 30,.4,.002
    rows = [state(t,p=(radius*cos(rate*t),radius*sin(rate*t),45),
                  v=(-radius*rate*sin(rate*t),radius*rate*cos(rate*t),0))
            for t in (-dt,0,dt)]
    r = derivatives(rows)[1]
    assert r["lateral_mps2"] == pytest.approx(radius*rate**2,rel=1e-6)
    assert r["actual_turn_radius_m"] == pytest.approx(radius,rel=1e-6)


def test_rotation_quaternion_signs_seam_axes_and_small_angle():
    a,b = q_axis((0,0,1),radians(179)),q_axis((0,0,1),radians(-179))
    assert rotation_vector(relative(a,b)) == pytest.approx((0,0,radians(2)))
    assert rotation_vector(relative(a,[-x for x in a])) == pytest.approx((0,0,0))
    axis = (1/sqrt(2),1/sqrt(2),0)
    rows = [state(t,q=q_axis(axis,.5*t)) for t in (0,.1,.2)]
    output = derivatives(rows)
    assert [output[0][f"omega_{k}_deg_s"] for k in "xyz"] == pytest.approx(
        [x*.5*180/pi for x in axis])
    assert output[1]["angular_accel_enu_deg_s2_exploratory"] == pytest.approx(0)
    assert rotation_vector(relative(IDENTITY,q_axis(axis,1e-13))) == pytest.approx(
        [x*1e-13 for x in axis],abs=1e-16)


def test_observation_interpolation_and_gap_rejection():
    rows = [state(t,p=(2*t,0,45),q=q_axis((0,0,1),.3*t)) for t in (0,.08,.16,.31,.39,.47)]
    spans = list(continuous(rows,.12))
    assert [len(s) for s in spans] == [3,3]
    result = [w for span in spans for w in observation_windows(span,10)]
    assert len(result) == 2
    assert result[0]["translation_m"] == pytest.approx(.2)
    assert result[0]["rotation_deg"] == pytest.approx(.03*180/pi)
    assert len(list(continuous([rows[0],state(.05,q=None),rows[1]],.12))) == 2
    assert len(list(continuous([rows[0],state(.05,p=(float("nan"),0,45)),rows[1]],.12))) == 2
    assert len(list(continuous([state(0,tick=0),state(.08,tick=2)],.12))) == 2


def test_lifecycle_curvature_and_hover():
    summary = {"experiment":{"step_s":1,"platform":"multirotor","geometry":{"entries":[{"sections":[{
        "segments":[{"id":"straight","primitive":"line","source_item_id":"leg","geometry":{}},
                    {"id":"curve","primitive":"arc","source_item_id":"turn","geometry":{"radius":30,"sweep":1,"center":[0,0]}}]}]}]}},
               "trajectory":{},"terminal":{}}
    rows = [state(t,segment="straight" if t<20 else "curve",phase="moving_tracking" if t<30 else "stationary_hold")
            for t in range(35)]
    intervals = [{"record":"valid_hover_interval","outcome":"completed","start_s":31,"end_s":34}]
    s,_ = characterize(rows,summary,intervals,"composite")
    assert s["windows"]["line_to_arc"]["sample_count"] == 5
    assert s["windows"]["acceptance"]["sample_count"] == 30
    assert s["windows"]["valid_authored_hover"]["sample_count"] == 3
    assert characterize(rows,summary,intervals,"composite")[0] == s
    assert statistics([None,float("nan")]) is None
    assert abs(statistics([179,-179],True)["mean"]) == pytest.approx(180)
