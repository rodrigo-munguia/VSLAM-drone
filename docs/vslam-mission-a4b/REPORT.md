# VSLAM-MISSION-A4b — Unified continuous reference tracking

**Outcome C. Both branches encountered the same effective horizontal acceleration and tilt limit.** On the 4 m/s northbound straight, velocity-only settled at **2.913 m/s** and unified settled at **2.915 m/s**. Both demanded more than the acceleration and tilt limits throughout the settled window, with nearly identical realized tilt. Unified's scheduled reference reached the 15 m lead cutoff and the aircraft braked to hold. Motor targets stayed far below the reported velocity rating.

Keep the A4a velocity executor as the default for geographical path tracking in the demonstrated lower-speed envelope. Preserve the independently selectable unified executor for timed-reference experiments. Run a separate controller-authority characterization before selecting a 4 m/s multirotor executor or proceeding to A5. A4b changed no gains or limits.

## Source audit

The [controller-authority table](AUTHORITY.md) traces the two branches from their references to the same Webots motor API. The unified cascade adds ENU position feedback and acceleration feedforward, has different velocity feedback gains, and computes collective thrust from the desired force. Both branches clip XY acceleration at 2.5 m/s² and use the same attitude conversion with a 12° combined target tilt, equivalent to approximately 2.085 m/s² in that conversion. Both then use the existing 25°/s setpoint slew, roll/pitch PD, yaw-rate loop, and signed motor mixer. The 576 rad/s unified ceiling limits collective before mixing. Each Webots motor reported the same 576 rad/s rating. Neither branch models horizontal drag compensation in the controller. The shared tilt bound and different vertical/collective treatment were the hypotheses entering flight.

## Reference and ownership

The dedicated launcher accepts `--executor velocity|unified`. Omitting it selects the A4a velocity branch. `--authority` adds driver telemetry to velocity-mode JSONL. The unified executor reuses the native Mavic, Earth world, staged controller, 8 ms GPS/IMU/gyro boundary and independent simulator heartbeat monitor. No ROS command subscriptions or services are created in native mode, including unified native mode. The default ROS driver and existing rest-to-rest services retain their dispatch paths. There is no asynchronous topic reference stream.

The reference is immutable and contains ENU position, velocity and acceleration, time, sequence, fixed absolute ENU heading, geometry IDs, progress and phase. The driver consumes it at the same simulation tick and passes its three vectors to the existing `unified_step`. ENU horizontal demand enters the existing yaw-aware attitude conversion. The native fixed-heading option reuses the A4a wrapped yaw error (gain 1.2/s and rate clamp 0.6 rad/s) with the existing yaw-rate controller. At the recorded sampling boundary, age is zero simulation ticks. GPS getters provide the current values, without an independent acquisition timestamp.

The stationary phase first holds the measured spawn target with zero velocity and acceleration feedforward. Existing jerk-limited rest-to-rest math supplies vertical ascent and horizontal entry acquisition. The physical capture gate checks position, speed and heading before starting the path clock. Startup rest-to-rest segments stay outside the existing ROS request manager. References link at rest with equal position and zero velocity and acceleration.

Path progress uses an analytic accelerate, constant-speed and brake schedule. Over each acceleration ramp, `v/v_cruise = 3u² − 2u³`, where `u` is the elapsed fraction. Integration gives `s = v_cruise T (u³ − u⁴/2)` and differentiation gives the tangential acceleration. The ramp duration caps tangential demand at 0.85 m/s². A route too short to reach requested cruise with that ramp is rejected. Spatial geometry provides unit tangent `T`, left normal `N` and signed curvature κ. The scheduled sample yields `p = path(s)`, `v = ṡ T`, and `a = s̈ T + ṡ² κ N`, with zero vertical derivatives at cruise. At tangent joins the velocity is continuous and the exact one-sided centripetal acceleration may step. For a 65 m-radius join at 4 m/s, the step is 0.246 m/s². The existing attitude slew limits the response. This slice neither smooths the acceleration independently nor changes the authored geometry. The long line/arc circuits were gated out of the runtime campaign, so join behavior has a geometry test and an analytical result.

The scheduled clock advances independently of measured progress. Actual progress uses a bounded forward projection window; committed segment and lap progression uses the physical sample and directed motion. Terminal capture requires entry into the last 0.45 m of committed progress, proximity and low speed with a two-second dwell. The result distinguishes geometric completion from meeting the cruise and lead criteria. If tangential lead exceeds 15 m or spatial tracking leaves the supported corridor, the clock is abandoned and a bounded recovery reference starts at the measured position and velocity. Recovery can deliberately re-anchor position and velocity to avoid chasing a stale moving target. There is no cruise clock slowing or recurrent re-anchoring. The 5 m acceptance bound and 15 m abort guard were declared in advance. [Acceptance criteria](ACCEPTANCE.md)

## Physical Webots results

The campaign used the same A4a route and profile files, physical Mavic, Earth world and native sensors, with SLAM disabled. The two executors use different startup trajectories and reach cruise at different times. The comparison uses the same settled-window rule and reports the full cruise window separately. The 4 m/s right orbit velocity baseline is the published A4a run with the identical route and profile. [A4a runtime summary](../vslam-mission-a4a/runtime-summary.txt)

| Fixture / executor | Target / settled mean (m/s) | Settled RMS cross-track (m) | Speed RMS (m/s) | Altitude RMS (m) | Heading RMS (deg) | Complete / stop time (s) |
|---|---:|---:|---:|---:|---:|---:|
| East / velocity | 3 / 3.000 | 0.001 | 0.0004 | 0.372 | 0.003 | 83.368 |
| East / unified | 3 / 2.983 | 0.003 | 0.017 | 0.088 | 0.003 | 97.888 |
| North / velocity | 4 / 2.913 | 0.142 | 1.087 | 0.424 | 0.003 | 84.544 |
| North / unified | 4 / 2.915 | 0.580 | 1.085 | 0.021 | 0.003 | 72.640, lead abort |
| Left R30 / velocity | 3 / 2.903 | 0.117 | 0.164 | 0.237 | 0.200 | 97.840 |
| Left R30 / unified | 3 / 2.880 | 0.868 | 0.170 | 0.042 | 0.211 | 105.936 |
| Right R30 / velocity | 4 / 3.000 | 0.130 | 1.010 | 0.436 | 0.192 | 97.520 |
| Right R30 / unified | 4 / 3.046 | 6.858 | 0.959 | 0.040 | 0.258 | 97.784 |

The eastbound unified run met the A4a tracking and A4b lead bounds. Its full-cruise lead peaked at 2.080 m and its minimum active speed was 2.714 m/s. The finite-difference checks of logged reference position and velocity agree with the analytic derivatives to roughly 10⁻⁶ SI units or better across the tested cruise intervals. Phase and terminal events were recorded against physics time. The east realtime and fast runs had **12,236 samples each** and an exact position match at logged precision. The fast run's visual capture and the realtime run's lack of rendering also made no observed difference.

Unified horizontal entry acquisition began at 33.256 s. It took 16.232 s for east, 14.848 s for north and 1.008 s for the orbit entries. The brake-and-hold phase took 8.400 s on the east straight, 7.144 s after the north abort, 8.840 s on the left orbit, and 16.392 s on the right orbit.

On the **northbound decision fixture**, unified advanced to 55.450 m scheduled progress versus 40.449 m physically committed. The full active cruise speed was 2.896 m/s on average, and the settled mean was 2.915 m/s. The abort left only 0.32 s of the predeclared settled window. The full 10.32 s cruise trace shows the approach to the same plateau and the growing lead. At the end of cruise, the unified velocity demand was at its 5.5 m/s bound and limited acceleration had magnitude 2.5 m/s² before the attitude conversion applied the tighter tilt bound. Settled realized tilt averaged 11.670° unified and 11.662° velocity; attitude slew was inactive in both windows. The end-of-cruise unified motor targets were about 70 rad/s and the peak in its full run was 96.4 rad/s, 16.7% of the reported limit. No unified collective-limit events occurred. GPS-derived steady acceleration was near zero despite sustained forward attitude. With longitudinal feedforward zero, the unified branch's growing position error raised velocity demand until the existing authority limited the response. This evidence supports a shared effective authority limit. It does not identify drag coefficients, individual rotor thrust, actuator angular speed or actual motor clipping below the API.

At closely matched realized speeds on the left orbit (2.903 vs 2.880 m/s), exact 0.300 m/s² centripetal feedforward accompanied **higher** cross-track RMS in unified (0.868 m vs 0.117 m). Unified held altitude more closely, yet reached 5.585 m lead and missed the 5 m criterion; the radial RMS alone passed. On the right orbit the 0.533 m/s² feedforward accompanied more position and velocity error and up to 7.980 m radial error. It captured the physical endpoint and counted one lap, while missing speed, radial and lead criteria. A fixed-time reference pulled ahead, unlike the A4a spatial law. These comparisons vary position feedback, acceleration feedforward, velocity feedback and collective mapping together; they do not isolate a causal feedforward effect. The 4 m/s north result gated out the optional 5 m/s characterization and both long 4 m/s canonical circuits.

### Smoke tests, lifecycle and telemetry

The initial stationary stage provided a constant position target and zero velocity/acceleration feedforward. Subsequent measured position and altitude followed the jerk-limited acquisition references, and the physical aircraft accelerated, curved at fixed heading, and braked. Straight heading and altitude errors are in the table. The native driver returned one position/velocity/acceleration record per 8 ms; no ticks or completion events were duplicated in the final logs.

A live SIGTERM at 56.600 s during active unified tracking returned 130 after braking and hold at 63.512 s. The terminal reference velocity and acceleration were zero and measured speed was 0.125 m/s. Stale-observation and injected producer failure runs braked from 54.792 s, settled to 0.123 m/s at 61.592 s and returned 1. Complete native-controller process loss returned 1 via the existing independent heartbeat monitor at 55.552 s. It terminated simulation because the main motor controller was unavailable to brake. The focused unified-mode test confirms that no ROS command endpoints are created.

A separate eastbound run attempted 12 ROS publications per competing topic for velocity, diagnostic attitude, diagnostic acceleration, and unified trajectory. All four publishers observed zero matching subscribers. The full aircraft position sequence and mission events matched the uncontested run exactly.

The [runtime summary](runtime-summary.txt) provides RMS/p95/max errors, minimum active speed, time windows, acceleration and tilt limit fractions, attitude slew, API motor targets, derivative checks and lifecycle events. Requested acceleration and controller-feedback contributions are reconstructed from the logged reference, measured data, controller gains and actual limited velocity demand. Norm-limited acceleration, target and slewed attitudes, collective and signed motor API targets are logged at the driver. Actual horizontal acceleration is estimated by GPS velocity differentiation. The API target is not a rotor-speed measurement. The experiment did not identify individual motor clipping inside the simulator, thrust or aerodynamic forces.

## Launch and reproduce

Run from the repository root in the same installed Webots/Jazzy environment used for A4a.

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
export PYTHONPATH="src/webot_package:$PYTHONPATH"
export PYTHONDONTWRITEBYTECODE=1
d=docs/vslam-mission-a4a
e=docs/contracts/examples
out=/tmp/mission-a4b
mkdir -p "$out"
fly() {
  local name=$1 mission=$2 profile=$3
  shift 3
  python3 -m webot_package.multirotor_webots --mission "$d/$mission.mission.json" \
    --profile "$profile" --log "$out/$name.jsonl" "$@"
}
p3="$d/mc-3.profile.json"
p4="$e/mc-fixed.profile.json"
fly east-v east "$p3" --executor velocity --authority
fly east-u east "$p3" --executor unified --render --images "$out/images" --capture-at 60
fly north-v north "$p4" --executor velocity --authority
fly north-u north "$p4" --executor unified
fly left30-v left30 "$p3" --executor velocity --authority
fly left30-u left30 "$p3" --executor unified --render --images "$out/images" --capture-at 70
fly right30-u right30 "$p4" --executor unified
fly east-realtime east "$p3" --executor unified --mode realtime
for fault in stale producer controller; do
  fly "$fault" east "$p3" --executor unified --inject-fault "$fault"
done
python3 tools/analysis/validate_mission_a4b.py "$out" --plots "$out/plots"
```

The northbound unified command returns 1 by design when the measured lead reaches the guard. To test cancellation, interrupt a realtime unified run during active tracking.

## Visual evidence

| Fixture | Trajectory | Time series |
|---|---|---|
| East 3 m/s | [Position](plots/east-u-trajectory.svg) | [Authority and timing](plots/east-u-authority.svg) |
| North 4 m/s | [Position](plots/north-u-trajectory.svg) | [Authority and timing](plots/north-u-authority.svg) |
| Left R30 at 3 m/s | [Position](plots/left30-u-trajectory.svg) | [Authority and timing](plots/left30-u-authority.svg) |
| Right R30 at 4 m/s | [Position](plots/right30-u-trajectory.svg) | [Authority and timing](plots/right30-u-authority.svg) |

| Eastbound at 60 s | Left orbit at 70 s |
|---|---|
| ![Actual Webots eastbound view](screenshots/east.jpg) | ![Actual Webots orbit view](screenshots/orbit.jpg) |

The black viewport inset is the inactive onboard camera. The charts use simulator telemetry.

## Regressions and files

- The A4a default velocity executor repeated the 3 m/s east and left-orbit routes and the 4 m/s north route with the previously measured outcomes. Unified A4b remains opt-in.
- All 162 selected tests passed, including the 153 A4a regression tests and nine new reference tests for curvature, analytical differentiation, timing, physical progression, braking and native selection.
- The standard Earth ROS unified waypoint plan at 4 m relative altitude completed all three requests with `SETTLED`. The standard legacy plan at 1 m relative altitude with `Unified_mission: false` also completed all three waypoints, including the 4 m out-and-back. The legacy run needed a retry after the prior simulator retained the default IPC port. The A4a legacy 4 m-altitude settling miss remains unresolved and was outside this retry.
- Changed [native multirotor launcher](../../src/webot_package/webot_package/multirotor_webots.py) and [Mavic driver](../../src/webot_package/webot_package/webot_robot_driver.py). Added [reference provider](../../src/webot_package/webot_package/multirotor_reference.py), [focused tests](../../src/webot_package/test/test_multirotor_reference.py), [analysis script](../../tools/analysis/validate_mission_a4b.py), and this report directory's audit, acceptance criteria, runtime summary, eight plots and two screenshots. No changes were made to the common geometry/compiler, unified controller law, fixed-wing, world assets, ROS launch files or SLAM.

**Outcome C is a measured authority result under this plant and configuration.** A4b stops at that comparison. The existing A4a path-following architecture remains preferable for the demonstrated lower-speed, spatial-tracking trials.
