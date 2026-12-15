"""Deterministic lifecycle checks for native mixed-action velocity execution."""

from math import pi, radians
from pathlib import Path

import pytest

from webot_package.mission_contract import load_mission, load_profile
from webot_package.multirotor_guidance import Observation, prepare, wrap
from webot_package.multirotor_mixed import MixedGuidance

DOCS = Path(__file__).resolve().parents[3] / "docs"


def guidance(name, tangent=False, mixed=True):
    mission = load_mission(DOCS / "vslam-mission-a6b" / f"{name}.mission.json")
    profile = load_profile(DOCS / ("vslam-mission-a5/tangent-5.profile.json" if tangent
                                   else "vslam-mission-a4d/h3.profile.json"))
    plan = prepare(mission, profile, accel_limit=4.5, tilt_limit=radians(25), gravity=9.81,
                   experimental_speed=True, experimental_headroom=True, tangent_heading=tangent,
                   mixed_actions=mixed)
    return MixedGuidance(plan, profile, 0.25, experimental_headroom=True,
                         tangent_yaw_feedforward=tangent)


def sample(law, time, *, error=0, height=0, speed=0, climb=0, heading=None):
    x, y, z = law.boundary.position
    yaw = law.heading if heading is None else heading
    return Observation(time, (x+error, y, z+height), (speed, 0, climb), (0, 0, yaw), 0)


def begin_capture(law):
    law.phase = "tracking"
    law.progress = law.path.length - 0.5
    law.motion_target()
    law.moving_finished(Observation(0, law.path.evaluate(law.progress).position,
                                    (1, 0, 0), (0, 0, law.heading), 0))


def events(law, name):
    return [event for event in law.mixed_events if event["event"] == name]


def test_compiled_order_and_executor_rejection():
    law = guidance("mixed-resume")
    assert [e["kind"] for e in law.plan.metadata()["actions"]] == ["move", "stop", "hover", "move"]
    assert law.plan.entries[2].position == (120, 40, 45)
    with pytest.raises(ValueError, match="waypoint.stop"):
        guidance("mixed-resume", mixed=False)


def test_envelope_clears_trim_and_caps_short_leg():
    law = guidance("short-leg")
    law.acquire_complete(0)
    law.stationary_target(sample(law, 0))
    law.stationary_target(sample(law, 1))
    law.stationary_target(sample(law, 2))
    law.stationary_target(sample(law, 3))
    assert law.phase == "accelerate"
    assert law.progress == 0
    law.speed_trim = 1.5
    speed, trim_enabled = law.motion_target()
    assert speed == pytest.approx(11**0.5)
    assert not trim_enabled and not law.speed_trim
    law.progress = 9
    assert law.motion_target()[0] == pytest.approx(1.1**0.5)
    assert len(events(law, "approach_started")) == 1


def test_stop_hover_gate_restart_and_exact_completion():
    law = guidance("straight-hover")
    begin_capture(law)
    for time, condition in enumerate(({}, {"error": .6}, {"height": .6}, {"speed": .16},
                                     {"climb": .16}, {"heading": law.heading+.06})):
        law.stationary_target(sample(law, time, **condition))
    assert not events(law, "block_completed")
    law.stationary_target(sample(law, 6))
    law.stationary_target(sample(law, 7))
    assert events(law, "block_completed") == [{"event": "block_completed", "block": 0}]
    assert law.boundary.item_id == "inspect"
    law.stationary_target(sample(law, 8))
    law.stationary_target(sample(law, 9))
    assert law.hover_since == 9
    law.stationary_target(sample(law, 12, error=.6))
    assert law.hover_since is None
    law.stationary_target(sample(law, 13))
    law.stationary_target(sample(law, 14))
    law.stationary_target(sample(law, 18.99))
    assert law.status is None
    law.stationary_target(sample(law, 19))
    assert law.status == "complete"
    assert [event["item"] for event in events(law, "action_completed")] == ["stop", "inspect"]
    assert law.events.count("mission_completed") == 1
    law.tick(sample(law, 20))
    assert [e["item"] for e in events(law, "action_completed")] == []  # no replay
    assert "mission_completed" not in law.events


@pytest.mark.parametrize("tangent", [False, True])
def test_reversal_resets_local_state_and_retains_heading_policy(tangent):
    law = guidance("out-and-back", tangent=tangent)
    law.index = 1
    heading = law.heading
    begin_capture(law)
    law.stationary_target(sample(law, 1))
    law.stationary_target(sample(law, 2))
    assert law.phase == "heading_prepare"
    assert abs(wrap(law.heading-heading)) == pytest.approx(pi if tangent else 0)
    if tangent:
        law.stationary_target(sample(law, 3, heading=heading))
        assert not law.gate_valid
    law.stationary_target(sample(law, 4))
    law.stationary_target(sample(law, 5))
    assert law.phase == "accelerate"
    assert law.block == 1 and law.progress == law.laps == law.speed_trim == 0
    assert law.distance_done == pytest.approx(law.plan.paths[0].length)


def test_cancel_in_hover_and_failure_timeout():
    law = guidance("straight-hover", tangent=True)
    begin_capture(law)
    for time in (0, 1, 2, 3):
        law.stationary_target(sample(law, time))
    assert law.phase == "hover"
    law.tick(sample(law, 3.25), cancel=True)
    assert law.status == "cancelled" and law.phase == "braking"
    assert law.heading_diagnostics["feedforward"] == 0
    assert not events(law, "action_completed")
    law = guidance("straight-stop")
    begin_capture(law)
    law.stationary_target(sample(law, 26, error=2))
    assert law.status == "failed" and "timeout" in law.cause
