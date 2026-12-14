# VSLAM-MISSION-A4a — Multirotor velocity-interface feasibility

**Outcome B. Proceed to a narrowly scoped MISSION-A4b feasibility slice.** Webots R2025a flew all seven nominal routes through the existing velocity branch, including two uninterrupted laps of each shared circuit. Path, altitude and fixed-heading errors met the declared targets. The 4 m/s missions missed the ground-speed target, and the velocity loop reached its combined acceleration/tilt limit throughout their active tracking intervals. The velocity interface is therefore insufficient for the requested 4 m/s experiment under the tested configuration.

## Integration and ownership

The A0 findings still apply. The legacy C++ `pointa` executor either publishes body velocity and waits for a stop or requests an acknowledged rest-to-rest unified trajectory. The external `Twist` callback stores its latest reference without ingress freshness. The unified driver branch already passes sampled position, velocity and acceleration into `unified_step`. A4a chose the in-process alternative: one independent native Webots launcher stages the existing physical Mavic and Earth site in a temporary project. It invokes the existing Python Mavic driver and passes an optional tick reference source. Its controller enables native GPS, IMU and gyro at the 8 ms physics rate. The default ROS driver path still creates its existing subscriptions, services and trajectory manager. In the opt-in mode the driver creates no ROS command endpoints, so legacy mission, keyboard, diagnostic, unified trajectory and competing velocity publishers have no command path to the aircraft. The World, URDF, common geometry, fixed-wing implementation, motor mixing, controller gains and SLAM interfaces are unchanged. [A0 audit](../vslam-mission-a0-audit.md)

One source observation, decision and application occur in the same native physics boundary. The logged acquisition time is the simulator read boundary, because native sensor getters expose values without an independent sample stamp. Guidance generation and driver application share that simulation timestamp. Zero logged command age means zero *simulation ticks* between sampling and use. CPU execution latency and motor-to-motion response are outside that measurement. Native tick sequence and timestamp anomalies are checked. An independent simulator supervisor observes the controller heartbeat and can terminate the simulation if a controller disappears. It changes only viewpoint position when captures are enabled.

## Guidance and preflight

The adapter consumes V1 capability validation and an existing `CompiledMission` containing one moving `Path`. It accepts lines, arcs, orbits and the existing explicit and rounded circuits at constant altitude. The initial Earth world requires `earth-aerial` / `world_up`, a reference altitude of 35–75 m, and a nominal route within ±225 m of the 500 m scene center. The 25 m reserve covers the tested tracking and braking corridor. With stationary takeoff at the existing spawn, acquisition starts only after altitude and fixed heading are established. The existing audited environment has static tops below 22.073 m. The checks screen the route and bounding site. They do not solve takeoff or en-route obstacle avoidance. Profiles require `continuous_holonomic`, fixed absolute ENU heading, simulator navigation, ground-horizontal speed of 1–4 m/s, profile maximum at most 4.5 m/s, first-tangent entry, brake-to-hold cancellation and end-simulation terminal policy. The turn screen uses 65% of the smaller of 2.5 m/s² and `g tan(12°)` as allowable lateral acceleration, then checks `v²/r`. At 4 m/s and 30 m radius, nominal demand is 0.533 m/s² or 3.11°. The screen is geometric and does not account for steady-flight drag or velocity-loop error.

The controller first climbs at the physical spawn, holds altitude and heading, then tracks the entry position before ramping onto the path. Horizontal reference is 0.45 s lookahead tangent times cruise plus bounded along-track speed trim, with left-normal cross-track feedback capped at 1.2 m/s. Its norm is limited by the profile and it slews at 0.85 m/s². The first interface smoke run commanded 3 m/s and settled near 2.4 m/s without speed trim. The subsequent campaign added bounded integral trim within the profile's existing maximum. No velocity-loop gain was changed. Progress uses a reachable interval around committed distance, forward velocity and a directed gate at the projection upper bound. The active geometry tracks segment and lap changes, and the final gate switches to braking. No pose field is used to steer the Mavic.

The driver uses measured yaw for ENU-to-body conversion `[c*E+s*N, -s*E+c*N]`. This matches native GPS-to-body velocity, while the legacy high-level C++ bridge applies its own lateral sign convention. The native yaw reference uses a wrapped absolute heading error with gain 1.2 s⁻¹ and a 0.6 rad/s rate limit. A 25° test from the existing spawn validated positive yaw correction and fixed heading during eastward and curved translation. Altitude error drives the existing vertical channel with proportional correction capped at 1.6 m/s command. The driver retains its existing vertical hold/climb hysteresis and tilt compensation.

## Actual Webots campaign

The [predeclared acceptance criteria](ACCEPTANCE.md) use settled straight/orbit samples after 10 s of tracking and all active tracking samples for composite acceptance. The startup ramp is based on reference slew time. It cannot hide runs that never reach the requested ground speed.

| Route / target speed | Cross-track RMS / max (m) | Speed RMS (m/s) | Altitude RMS (m) | Heading RMS (deg) | Result |
|---|---:|---:|---:|---:|---|
| East straight, 3 m/s | 0.0013 / 0.0013 | 0.0004 | 0.372 | 0.003 | Meets straight thresholds |
| North straight, 4 m/s | 0.142 / 0.142 | 1.087 | 0.424 | 0.003 | Speed miss |
| Left orbit R30, 3 m/s | 0.117 / 0.247 | 0.164 | 0.237 | 0.200 | Tracking thresholds met, sustained inner limit |
| Right orbit R30, 4 m/s | 0.130 / 0.218 | 1.010 | 0.436 | 0.192 | Speed miss |
| Left orbit R65, 4 m/s | 0.109 / 0.168 | 1.052 | 0.262 | 0.092 | Speed miss |
| Rounded rectangle R65, 4 m/s | 0.101 / 0.169 | 1.034 | 0.408 | 0.067 | Speed miss |
| Racetrack R60, 4 m/s | 0.084 / 0.170 | 1.040 | 0.383 | 0.069 | Speed miss |

The two canonical inputs are the original common V1 files, with 15 and 7 segment-entry events respectively. The rectangle's lap times were 340.688 and 596.992 s from lift-off, and the racetrack's were 328.448 and 574.424 s. Each completed once. Their minimum active horizontal speeds were **2.761 and 2.760 m/s** and their means were **2.980 and 2.978 m/s**. No stop occurred at an ordinary join. Within ±2 s of segment changes, cross-track RMS was 0.106 and 0.044 m, and minimum speeds were 2.766 and 2.765 m/s. The circuits settled to 0.046 m/s after approximately 7.36 s of terminal braking and hold dwell. Their entry acquisition completed at 81.344 and 79.448 s after simulation start.

The three orbit mean radii were 30.081, 30.061 and 65.018 m. Observed lateral acceleration mean magnitudes were 0.282, 0.302 and 0.136 m/s². The 4 m/s orbit and composite runs peaked at roughly 12–13° in individual roll and pitch components as direction changed. Full error RMS, p95 and maxima, active-window speeds, startup and hold times, turn-gate statistics, lateral acceleration and saturation fractions are in the [runtime summary](runtime-summary.txt). The summary derives lateral acceleration by differencing native GPS velocity over 0.16 s. Its saturation indicator is reconstructed from the actual velocity error, controller gain and combined acceleration/tilt threshold. It does not represent measured motor clipping.

### Timing and repeatability

The rightward 30 m orbit completed in 97.520 simulated seconds in both accelerated runs and the realtime run. Logged physical positions and event ticks matched at every sample in these three runs. This is measured repeatability for this fixture. Each run logged one consecutive sensor/controller boundary per 8 ms physics step. Maximum interval error across the campaign was below 8 × 10⁻¹⁴ s, with no missing or duplicated ticks and no simulated ingress delay. ROS scheduling is outside the experimental command path.

### Why A4b is justified

In the 4 m/s northbound straight, the guidance command spent 98% of the tracking interval at the 4.5 m/s profile limit while the aircraft settled at 2.913 m/s. The inner loop demanded more than its combined authority for 100% of the measured interval. Both canonical circuits did the same even on straights, so sharp geometry transitions, absolute heading error and ROS latency do not account for the observed shortfall. The report attributes the shortfall to bounded velocity-reference and effective acceleration/tilt authority under the existing physical plant. The experiment does not identify individual drag terms.

A4b should compare an independently selectable, simulation-timed position/velocity/acceleration source through the existing `unified_step` cascade on the same routes and plant. Curvature feedforward and synchronized position error would remove the need to generate all desired acceleration indirectly through velocity error. The measurements do not show that feedforward alone will make 4 m/s feasible, since authority was limiting even on a straight. Use the existing gains and instrument the unified branch's effective force, tilt and velocity limits in that comparison. Defer the A5 heading expansion until the translational result is established.

## Reproduce the campaign

From the repository root, use installed Webots and the sourced Jazzy workspace.

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
export PYTHONPATH="src/webot_package:$PYTHONPATH"
export PYTHONDONTWRITEBYTECODE=1
data=docs/vslam-mission-a4a
examples=docs/contracts/examples
out=/tmp/mission-a4a
mkdir -p "$out"
fly() {
  local name=$1 mission=$2 profile=$3
  shift 3
  python3 -m webot_package.multirotor_webots --mission "$mission" --profile "$profile" \
    --log "$out/$name.jsonl" "$@"
}
p3="$data/mc-3.profile.json"
p4="$examples/mc-fixed.profile.json"
fly east "$data/east.mission.json" "$p3" --render --images "$out/images" --capture-at 55
fly north "$data/north.mission.json" "$p4"
fly left30 "$data/left30.mission.json" "$p3"
fly right30 "$data/right30.mission.json" "$p4" --render --images "$out/images" --capture-at 60
fly left65 "$data/left65.mission.json" "$p4"
fly rectangle "$examples/earth-rectangle.mission.json" "$p4"
fly racetrack "$examples/earth-racetrack.mission.json" "$p4"
fly right30_repeat "$data/right30.mission.json" "$p4"
fly right30_realtime "$data/right30.mission.json" "$p4" --mode realtime
for fault in producer stale controller; do
  fly "$fault" "$data/east.mission.json" "$p3" --inject-fault "$fault"
done
python3 tools/analysis/validate_mission_a4a.py "$out" --plots "$out/plots"
```

For a cancellation test, run the east mission in realtime and press Ctrl-C during continuous translation. A compatible user-authored route can replace either fixture JSON. Run the launcher with `--help` for exact options. Use a separately isolated ROS domain to attempt competing `/cmd_vel`, diagnostic or unified inputs.

## Visual evidence

The offline trajectory charts show simulated position and guidance reference. The time-series charts show cross-track error, speed, altitude, heading, roll/pitch and command timing.

| Mission | Trajectory | Telemetry |
|---|---|---|
| East straight | [Trajectory](plots/east-trajectory.svg) | [Telemetry](plots/east-telemetry.svg) |
| Right orbit | [Trajectory](plots/right30-trajectory.svg) | [Telemetry](plots/right30-telemetry.svg) |
| Canonical rectangle | [Trajectory](plots/rectangle-trajectory.svg) | [Telemetry](plots/rectangle-telemetry.svg) |
| Canonical racetrack | [Trajectory](plots/racetrack-trajectory.svg) | [Telemetry](plots/racetrack-telemetry.svg) |

| Eastbound at 43 simulated seconds | Right orbit at 60 simulated seconds |
|---|---|
| ![Physical Webots Mavic in eastbound flight](screenshots/east.jpg) | ![Physical Webots Mavic in a right orbit](screenshots/orbit.jpg) |

These are actual Webots viewport captures. The chase view is visual only. The dark inset is the inactive onboard camera panel.

## Lifecycle and regression evidence

- SIGTERM during eastbound flight returned 130. The aircraft began braking at 41.336 s and established hold at 47.696 s, with zero XY command and 0.045 m/s realized ground speed. A successful completion separately emits exactly one completion event and returns 0 after braking and hold.
- Injected producer failure and a one-tick stale observation separately returned 1. Both replaced the reference with zero at 38.160 s and retained zero through termination at 41.160 s. Final measured ground speed was 0.104 m/s. Loss of the entire controller process returned 1 at 38.912 s, 0.752 simulated seconds after the scheduled fault. This case terminates physics through the independent monitor because the flight controller is unavailable to brake.
- During a separate realtime flight, ROS publishers sent competing velocity, attitude, acceleration and unified trajectory messages in an isolated domain. The aircraft's entire observed position sequence matched the uncontested run exactly. A wrong-platform profile returned 2 and created no flight log. The default external ROS `Twist` path retains its existing freshness behavior.
- All 153 selected tests passed. They include 19 A1, 25 A2, 13 A3a, 12 FW-A1 and 8 A3b standalone tests, 8 focused A4a tests, and existing multirotor controller and trajectory tests. The native ownership unit test verifies that this mode creates no ROS command endpoints. Guidance tests cover coordinate conversion, wrapped heading, branch restriction, lap seam, preflight, stale data and cancellation.
- The existing Earth ROS/Webots launch executed three unified `pointa` targets at 4 m relative altitude, including a 5 m out-and-back. All three issued `SETTLED` and the controller finished the plan. The existing legacy velocity `pointa` branch settled and completed a 4 m out-and-back at 1 m relative altitude using the same launch and `Unified_mission: false`. An earlier 4 m-altitude legacy attempt stopped progressing at the first waypoint while telemetry showed altitude outside the configured settling band. The passing legacy regression is the 1 m plan. The first parallel Mars attempt encountered a Webots IPC-port collision, and the two successful regressions used sequential standard Earth launches.
- The fixed-wing launcher reran the canonical two-lap rectangle in Webots and completed at tick 12,823 (102.584 s), matching the A3b result.
- The report's scope covers the tested Earth site and constant altitude. Competing producers cannot attach to the experimental reference source. The heartbeat monitor uses advancing simulation time. An unresponsive simulator that stops its entire physics clock also stops vehicle movement, and the simulator-side monitor cannot continue in that condition.

## Files

- Added [multirotor guidance](../../src/webot_package/webot_package/multirotor_guidance.py), [native Webots launcher](../../src/webot_package/webot_package/multirotor_webots.py), [controller entry](../../src/webot_package/controllers/mc_a4a/mc_a4a.py) and [independent monitor](../../src/webot_package/controllers/mc_a4a_monitor/mc_a4a_monitor.py).
- Modified [Mavic driver](../../src/webot_package/webot_package/webot_robot_driver.py) to accept the opt-in native tick source and bypass the ROS command interface only when that source is supplied.
- Added [focused tests](../../src/webot_package/test/test_multirotor_guidance.py), [evidence verifier](../../tools/analysis/validate_mission_a4a.py), and the fixtures, thresholds, runtime summary, screenshots and plots in this report directory.
