#!/usr/bin/env python3
"""Replay existing guard checks to identify the rejected numerical state."""

import json
from math import atan2, degrees, hypot, sqrt
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch
from webot_package import fixed_wing_model as fw
from webot_package.environmental_disturbance import parse_environment
from webot_package.fixed_wing_disturbance import ResponseState, parse_response
from webot_package.fixed_wing_guidance import update
from webot_package.fixed_wing_mission import load_run
from webot_package.fixed_wing_webots import _initialize_fluctuations

root = Path('src/webot_package')
docs = Path('docs')
route = docs/'vslam-fw-a3d/north-long.mission.json'
world = root/'worlds/earth_aerial_a3d0_380_extended.wbt'
resource = root/'resource'
response = parse_response((resource/'disturbance_responses/fw-response-default.json').read_bytes())
loaded = fw._realized_flow

def diagnose(profile, condition):
    env = parse_environment((resource/f'disturbances/fw-disturbance-{condition}.json').read_bytes())
    run = load_run(route, profile, world, fw.Config(), wind=env.mean)
    airspeeds = []
    last_valid = None
    rejection = None
    def check(config, state, rates, flow, forcing, maximum):
        nonlocal rejection
        try:
            result = loaded(config, state, rates, flow, forcing, maximum)
        except fw.EnvelopeError:
            vector = tuple(v-w for v,w in zip(flow.ground_velocity(rates.position), forcing.total))
            speed = hypot(*vector)
            forward,left,up=(sum(v*r for v,r in zip(vector,axis)) for axis in zip(*fw._orientation(state)))
            rejection = dict(time_s=state.time_s, actual_airspeed_mps=speed, lower_mps=fw.MIN_CRUISE,
                upper_mps=min(fw.MAX_CRUISE,maximum), apparent_alpha_deg=degrees(atan2(-up,forward)),
                apparent_sideslip_deg=degrees(atan2(left,hypot(forward,up))),
                actual_flight_path_deg=degrees(atan2(vector[2],hypot(*vector[:2]))),
                stall_ratio=speed/(config.stall_speed*sqrt(rates.load)), protected_ratio=config.stall_margin,
                alpha_limit_deg=degrees(config.max_alpha), flight_path_limit_deg=degrees(config.max_flight_path),
                raw_fluctuation_enu_mps=forcing.fluctuation)
            raise
        airspeeds.append(result[1])
        return result
    with patch.object(fw,'_realized_flow',check):
        try:
            run,timeline,_ = _initialize_fluctuations(run,env,response)
            update_row = run.initial
            state = update_row.tracking.snapshot.state
            last_valid = state.time_s
            transient = ResponseState()
            while update_row.command and state.time_s < run.max_ticks*run.plan.aircraft.step_s:
                snap,transient,_ = fw.step_disturbed(run.plan.aircraft,state,update_row.command,timeline,
                                                     response,transient,run.plan.profile.speed.max_mps)
                state = snap.state
                last_valid = state.time_s
                update_row = update(run.plan,snap,update_row.progress)
            return dict(outcome=update_row.progress.status,last_valid_s=last_valid,
                        actual_airspeed_range_mps=[min(airspeeds),max(airspeeds)])
        except fw.EnvelopeError as error:
            return dict(outcome=str(error),last_valid_s=last_valid,rejection=rejection)

def main():
    p10=docs/'vslam-mission-a7/fw-10.profile.json'
    p25=docs/'vslam-mission-a3b/fw-25.profile.json'
    results = {f'{speed}-{condition}': diagnose(profile,condition)
               for speed,profile,condition in ((10,p10,'moderate'),(10,p10,'light'),(25,p25,'moderate'))}
    with TemporaryDirectory() as d:
        profile_data=json.loads(p25.read_text())
        for speed in (12,24):
            profile_data['speed']['target_mps'] = speed
            p=Path(d)/'interior.profile.json'
            p.write_text(json.dumps(profile_data))
            results[f'{speed}-moderate-model-only'] = diagnose(p,'moderate')
    print(json.dumps(results,indent=2))


if __name__ == "__main__":
    main()
