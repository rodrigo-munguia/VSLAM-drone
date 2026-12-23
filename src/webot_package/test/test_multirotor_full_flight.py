"""Explicit vertical actions through the production native velocity lifecycle."""
import json
from pathlib import Path

import pytest

from webot_package.mission_contract import ContractError, load_mission, load_profile
from webot_package.mission_geometry import GeometryError, VerticalAction, compile_mission
from webot_package.multirotor_guidance import Observation, prepare
from webot_package.multirotor_mixed import MixedGuidance
from webot_package.multirotor_site import EARTH_SITE

TOUCHDOWN_Z = EARTH_SITE.touchdown_z_m

DOCS = Path(__file__).resolve().parents[3] / "docs"
MISSION = DOCS / "vslam-mission-a8b/earth-full-flight.mission.json"


def prepare_flight(mission=None, mixed=True):
    profile = load_profile(DOCS / "vslam-mission-a4a/mc-3.profile.json")
    mission = load_mission(MISSION) if mission is None else mission
    plan = prepare(mission, profile, accel_limit=2.5, tilt_limit=.21, gravity=9.81,
                   mixed_actions=mixed)
    return MixedGuidance(plan, profile, .25)


def test_full_flight_compiles_and_unsupported_executors_reject():
    mission = load_mission(MISSION)
    entries = compile_mission(mission).entries
    assert isinstance(entries[0], VerticalAction) and entries[0].item_id == "lift"
    assert isinstance(entries[-1], VerticalAction) and entries[-1].item_id == "land"
    assert prepare_flight().plan.paths[0].segments[1].source_item_id == "left-turn"
    with pytest.raises(ContractError, match="vertical_takeoff"):
        prepare_flight(mission, mixed=False)
    from webot_package.fixed_wing_mission import EXECUTOR
    from webot_package.mission_contract import validate_semantics
    fixed = load_profile(DOCS / "contracts/examples/fw-forward.profile.json")
    assert any(d.item_id == "lift" for d in validate_semantics(mission, fixed, EXECUTOR))


@pytest.mark.parametrize(("change", "error", "message"), [
    ("order", GeometryError, "initial takeoff"),
    ("nonvertical", GeometryError, "one XY"),
    ("ascent", GeometryError, "vertical direction"),
    ("descent", GeometryError, "vertical direction"),
    ("discontinuity", GeometryError, "position|continu"),
    ("datum", ValueError, "audited earth-aerial pad"),
])
def test_invalid_vertical_preflight(tmp_path, change, error, message):
    document = json.loads(MISSION.read_text())
    items = document["items"]
    if change == "order":
        items.insert(1, items.pop())
    elif change == "nonvertical":
        items[0]["to"][0] = 1
    elif change == "ascent":
        items[0]["to"][2] = 10
    elif change == "descent":
        items[-1]["to"][2] = 50
    elif change == "discontinuity":
        items[-1]["from"][2] = 41
    else:
        items[-1]["to"][2] = 15.7
    path = tmp_path / "mission.json"
    path.write_text(json.dumps(document))
    with pytest.raises(error, match=message):
        prepare_flight(load_mission(path))


def tick(law, time, z, *, contact=False, cancel=False, x=0, y=0):
    return law.tick(Observation(time, (x, y, z), (0, 0, 0), (0, 0, law.heading), 0, contact),
                    cancel=cancel)


def begin_landing(law):
    law.index = len(law.plan.entries) - 1
    law.block = len(law.plan.paths) - 1
    law.path = law.plan.paths[-1]
    law.progress = law.path.length
    law.begin_stationary(0)
    law.motors_armed = True
    for i in range(5):
        tick(law, i / 4, 40)
    assert law.phase == "vertical_land"
    assert law.status is None


def test_grounded_takeoff_and_native_path_entry():
    law = prepare_flight()
    for i in range(6):
        tick(law, i / 4, TOUCHDOWN_Z)
    assert not law.motors_armed
    for i in range(6, 11):
        tick(law, i / 4, TOUCHDOWN_Z, contact=True)
    assert law.phase == "vertical_takeoff" and law.motors_armed
    assert tick(law, 2.75, 20)[1] > 0
    for i in range(12, 17):
        tick(law, i / 4, 40)
    assert law.phase == "heading_prepare"
    assert {"event": "takeoff_completed", "item": "lift"} in law.mixed_events
    for i in range(17, 22):
        tick(law, i / 4, 40)
    assert law.phase == "accelerate" and law.index == 0


@pytest.mark.parametrize("cancel", [False, True])
def test_landing_needs_contact_and_dwell(cancel):
    law = prepare_flight()
    begin_landing(law)
    assert tick(law, 1.25, 25, cancel=cancel)[1] == -1
    tick(law, 1.5, TOUCHDOWN_Z)
    assert not law.motors_armed and law.phase == "touchdown_settling"
    for i in range(7, 13):
        tick(law, i / 4, TOUCHDOWN_Z)
    assert law.phase == "touchdown_settling"
    for i in range(13, 18):
        tick(law, i / 4, TOUCHDOWN_Z, contact=True)
    assert law.phase == "landed"
    assert law.status == ("cancelled" if cancel else "complete")
    assert ("mission_completed" in law.events) is not cancel


@pytest.mark.parametrize("phase", ["grounded_preparation", "vertical_takeoff", "tracking"])
def test_cancel_without_automatic_landing(phase):
    law = prepare_flight()
    law.phase = phase
    tick(law, 0, 30, cancel=True)
    assert law.status == "cancelled" and law.terminal_context == phase
    assert law.phase == ("hold" if phase == "grounded_preparation" else "braking")
    assert not law.landing_started


def test_landing_timeout_is_failure():
    law = prepare_flight()
    begin_landing(law)
    law.action_since = -101
    tick(law, 1.25, 35)
    assert law.status == "failed"
    assert law.phase == "hold" and law.terminal_context == "vertical_land"


def test_driver_uses_native_motor_ownership_without_ros(monkeypatch):
    from types import SimpleNamespace
    from webot_package import webot_robot_driver as module

    def unexpected_ros(*args, **kwargs):
        pytest.fail("native driver must not initialize ROS command ingress")

    monkeypatch.setattr(module.rclpy, "init", unexpected_ros)
    monkeypatch.setattr(module, "Logger", lambda _: None)
    monkeypatch.setattr(module, "K_VERTICAL_THRUST", module.K_VERTICAL_THRUST)
    motor_commands = []
    device = SimpleNamespace(
        enable=lambda _: None, setPosition=lambda _: None, setVelocity=motor_commands.append,
    )
    robot = SimpleNamespace(getDevice=lambda _: device, getBasicTimeStep=lambda: 8)
    driver = module.MavicDriver()
    driver.init(SimpleNamespace(robot=robot), {}, tick_reference=lambda *args: None,
                native_full_flight=True)
    assert motor_commands == [0] * 4
    assert not driver._native_motors_armed
    driver.set_native_flight_state(True, None)
    driver.set_native_flight_state(True, TOUCHDOWN_Z)
    assert driver._MavicDriver__land and driver._native_motors_armed
    driver.set_native_flight_state(False, TOUCHDOWN_Z)
    assert not driver._native_motors_armed


def test_legacy_landing_service_still_leaves_unified_mode():
    from types import SimpleNamespace
    from webot_package.webot_robot_driver import MavicDriver

    driver = MavicDriver()
    driver._MavicDriver__node = SimpleNamespace(
        get_logger=lambda: SimpleNamespace(info=lambda _: None)
    )
    driver.gps_x, driver.gps_y = 2, 0
    transitions = []
    driver._exit_unified_mode = lambda: transitions.append("legacy exit")
    response = driver._MavicDriver__service_callback(SimpleNamespace(cmd=ord("l")), SimpleNamespace())
    assert response.response and driver._MavicDriver__land and transitions == ["legacy exit"]


def test_common_result_geometry_exports_vertical_actions():
    from webot_package.mission_results import geometry

    entries = geometry(MISSION)["entries"]
    assert entries[0]["kind"] == "vertical_takeoff"
    assert entries[-1]["kind"] == "vertical_land"
    assert entries[-1]["end"][2] == TOUCHDOWN_Z
    assert "length_m" not in entries[0]
