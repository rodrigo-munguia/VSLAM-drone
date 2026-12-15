"""Run the existing disturbed kinematic predictor without Webots."""
import json
from math import degrees, hypot

from webot_package import fixed_wing_model as fw
from webot_package.environmental_disturbance import parse_environment
from webot_package.fixed_wing_disturbance import ResponseState, parse_response
from webot_package.fixed_wing_guidance import update
from webot_package.fixed_wing_mission import load_run
from webot_package.fixed_wing_webots import _initialize_fluctuations
from pathlib import Path

root = Path("docs/vslam-fw-a6-final")
environment = parse_environment((root/"disturbance.json").read_bytes())
response = parse_response(Path("src/webot_package/resource/disturbance_responses/fw-response-default.json").read_bytes())
run = load_run(root/"mission.json", Path("docs/contracts/examples/fw-forward.profile.json"),
               Path("src/webot_package/worlds/earth_aerial_a3d0_380_extended.wbt"), fw.Config(),
               wind=environment.mean)
run, timeline, _ = _initialize_fluctuations(run, environment, response)
cursor = run.initial
state = cursor.tracking.snapshot.state
response_state = ResponseState()
min_stall, max_bank = float("inf"), 0
airspeed, speed = [], []
while cursor.command and state.time_s < run.max_ticks*run.plan.aircraft.step_s:
    snapshot, response_state, _ = fw.step_disturbed(
        run.plan.aircraft, state, cursor.command, timeline, response, response_state,
        run.plan.profile.speed.max_mps)
    state = snapshot.state
    airspeed.append(state.airspeed)
    speed.append(hypot(*snapshot.ground_velocity[:2]))
    min_stall = min(min_stall, snapshot.stall_ratio)
    max_bank = max(max_bank,abs(degrees(state.bank)))
    cursor = update(run.plan,snapshot,cursor.progress)
result = dict(outcome=cursor.progress.status, duration_s=state.time_s,
              min_stall_ratio=min_stall, max_abs_bank_deg=max_bank,
              airspeed_mps=[min(airspeed),max(airspeed)], ground_speed_mps=[min(speed),max(speed)])
print(json.dumps(result,indent=2))
assert cursor.progress.status == "complete"
