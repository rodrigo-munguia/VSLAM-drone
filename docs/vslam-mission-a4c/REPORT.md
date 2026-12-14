# VSLAM-MISSION-A4c — Multirotor authority characterization

**Outcome C. NO-GO for 5 m/s MISSION-A5.** At the maximum tested authority, 30° and 5.5 m/s², the 5 m/s northbound mission sustained **4.285 m/s** for 30.984 settled seconds. It reached that same speed at 20° and 3.5 m/s². Across the plateau the velocity executor commanded its full 5.5 m/s reference, while horizontal acceleration and combined tilt had headroom. Raising those two limits further within the tested range had no effect.

The lowest tested configuration that reached the straight-flight plateau, **E2 (20° / 3.5 m/s²)**, demonstrated a lower-speed operating envelope. With a 4 m/s target and a separately declared 5.5 m/s maximum reference, the orbit and canonical rectangle sustained **3.996 and 4.000 m/s**, respectively. This is an experimental fallback for lower-speed research. Keep the A4a velocity executor and 12° / 2.5 m/s² production defaults.

## Historical and physical audit

The predecessor evidence established the original 2.913–2.915 m/s plateau, approximately 11.67° realized tilt, and no persistent attitude slew activity. [A4b report](../vslam-mission-a4b/REPORT.md) · [A4b authority audit](../vslam-mission-a4b/AUTHORITY.md)

- Repository history introduces both limits in `2f188776`. The velocity driver defines `K_ACCEL_XY_MAX=2.5` and `K_TILT_MAX=12°`; the unified module defines `A_MAX_XY=2.5` and `TILT_MAX=12°`. Unified XY acceleration still passes through the driver's common attitude conversion. The recorded implementation rationale is consistency between those limiting stages. The repository did not establish why 12° was chosen as the exact initial value.
- In `a8b11f2e`, A3g changed the unified trajectory schedule from 3 to 5 m/s and tracker velocity ceiling from 3.5 to 5.5 m/s while retaining 2.5 m/s² and 12°. The source comment calls the 5 m/s cruise validated, but it supplies no measured speed trace. The current ROS launch defaults agree with the changed source, while the README table lists the earlier values. Archived position CSVs lacked a verified linkage between the authority configuration, commanded cruise, and attained sustained speed for that historical trial. The comment alone is insufficient to establish historical realized cruise. [Current ROS launch](../../src/webot_package/launch/robot_launch.py) · [README](../../README.md)
- Legacy velocity `pointa` drives the same body-velocity P and horizontal attitude conversion as A4a. Unified waypoint execution adds velocity and acceleration feedforward and ENU error correction, then uses the same horizontal conversion. Both feed the existing 25°/s attitude slew and PD/mixer. The native A4a guidance limit is the profile's vector magnitude cap. The A4b cascade internally caps XY demand at 5.5 m/s. The legacy high-level executor has its own limits. [Mavic driver](../../src/webot_package/webot_package/webot_robot_driver.py) · [Unified cascade](../../src/webot_package/webot_package/unified_position_control.py)
- The audited Earth scene uses 9.81 m/s² gravity, ENU, 8 ms simulation steps, and world linear and angular damping each set to 0.5. Its R2023a Mavic PROTO specifies a 0.4 kg main body, separately modeled subcomponents and four signed propeller thrust coefficients of magnitude 0.00026. It reports a 576 rad/s speed limit and 30 N·m torque limit per motor. The unified controller uses a separate effective mass estimate of 0.50 kg for its force mapping. The campaign did not alter physics settings or estimate individual aerodynamic forces. [Earth world](../../src/webot_package/worlds/earth_aerial.wbt) · [Cyberbotics Mavic2Pro PROTO](https://raw.githubusercontent.com/cyberbotics/webots/R2023a/projects/robots/dji/mavic/protos/Mavic2Pro.proto)

## Experimental configuration

The dedicated launcher independently accepts `--max-tilt-deg` and `--max-horizontal-accel`, bounded to positive finite values up to 30° and 5.5 m/s². Both default to E0. The validated immutable settings are copied to the private native controller spec and written to metadata with the effective horizontal acceleration limit. They apply to the selected branch's horizontal acceleration clamp and the common acceleration-to-attitude conversion. The existing vertical thrust mapping and its original cosine-compensation settings, gains, slew, yaw law, motor mixer, plant and ordinary ROS ownership are preserved.

The separate `--experimental-speed` flag permits authored ground-speed profiles up to 5 m/s and a reference maximum up to 5.5 m/s. The 5 m/s profile explicitly declares both. The 4 m/s sweep used the existing profile with a 4.5 m/s reference maximum. The lower-speed fallback separately authorizes a 5.5 m/s reference maximum at a 4 m/s target. The unified branch retains its existing 5.5 m/s internal velocity demand ceiling. Authority limits and reference limits can be changed independently by selecting these options and profiles.

The ideal combined horizontal bound is `min(a_xy_max, g tan(tilt_max))`. The XY acceleration limiter acts first, then the attitude conversion applies the combined tilt bound. For a 30 m turn at 5 m/s, centripetal acceleration alone is 0.833 m/s². Resistance, longitudinal changes and corrective demand also use that authority. The [predeclared acceptance criteria](ACCEPTANCE.md) specify windows, error bands and a straight-flight reserve test.

## Straight-flight sweep

The baseline used the unchanged A4a northbound fixture. All **10,568 tick objects matched the A4b velocity trace exactly**. The longer sweep runs used a 210 m northbound segment at the same 45 m world-up altitude, on the original 500 × 500 m Earth world. The extension ended 60 m inside the terrain boundary, so no larger world or asset change was needed. All ten sweep runs physically completed and braked into hold. Tracking acceptance remains separate from physical completion.

| Config | Tilt / accel limit | Effective authority (m/s²) | Mean at 4 m/s target | Mean at 5 m/s target | Realized mean tilt at 5 target | Settled limiter at 5 target |
|---|---|---:|---:|---:|---:|---|
| E0 | 12° / 2.5 | 2.085 | 2.913 m/s | 2.913 m/s | 11.662° | XY and tilt |
| E1 | 15° / 2.5 | 2.500 | 3.503 m/s | 3.510 m/s | 13.964° | XY |
| E2 | 20° / 3.5 | 3.500 | 3.503 m/s | 4.285 m/s | 16.889° | Velocity reference |
| E3 | 25° / 4.5 | 4.500 | 3.503 m/s | 4.285 m/s | 16.889° | Velocity reference |
| E4 | 30° / 5.5 | 5.500 | 3.503 m/s | 4.285 m/s | 16.889° | Velocity reference |

E1 changes tilt alone and exposes the original 2.5 m/s² XY clamp. E2–E4 spent the entire settled 5 m/s interval at the profile's 5.5 m/s command maximum, with 3.040 m/s² demand and no settled XY clamp, tilt clamp or attitude slew. E2's demand was just under its 3.149 m/s² straight-flight reserve criterion, but it missed the primary speed criterion by 0.715 m/s. Increasing authority left the 4 m/s target plateau at 3.503 m/s once the 4.5 m/s profile ceiling limited that case. At E2–E4 the 5 m/s straight-flight XTE and altitude RMS were 0.075 and 0.115 m. The camera-enabled E2 repeat matched all **11,782** logged tick objects exactly.

Peak settled motor API targets were approximately 70.9 rad/s on the E2–E4 5 m/s straights, with approximately 70.7 rad/s mean collective. In the complete representative run, the largest API target was under 17% of the reported 576 rad/s limit. These are commands and reported limits, not measurements of rotor angular speed, thrust, or reserve. GPS-differenced steady net acceleration was effectively zero. The attitude setpoint and realized attitude remained stable on the plateau.

### Exploratory equilibrium estimate

Using the three distinct 5 m/s-request straight plateaus, `g tan(realized tilt)` was approximately 2.025, 2.440 and 2.978 m/s² at 2.913, 3.510 and 4.285 m/s. A through-origin linear fit gives approximately 0.695 s⁻¹ with 0.00002 m/s² RMS residual at the reported rounding. A through-origin quadratic fit gives 0.182 m⁻¹ and approximately 0.366 m/s² RMS residual. The unusually small linear residual compares three deterministic, rounded equilibrium points. It provides no independent uncertainty interval or calibrated drag coefficient.

The extrapolated linear relationship implies about 3.48 m/s² for 5 m/s steady level flight. The velocity P loop at a 5.5 m/s command and 5 m/s realized speed would produce only 1.25 m/s² in straight flight. Even at the 4.75 m/s acceptance floor it would produce only 1.875 m/s². This explains the observed ceiling more directly than the physical tilt limit alone. A follow-up could explicitly characterize velocity-demand headroom and steady resistance inside the E2–E4 physical authority bounds. It would require a separately authorized reference or control-policy change. A4c kept the tested velocity-demand ceilings.

## Curved flight, lower-speed operation and cancellation

There was no validated 5 m/s candidate. The E4 orbit and rectangle deliberately characterize the upper tested authority. The 5 m/s racetrack was deferred because both completed 5 m/s-request curves missed speed acceptance.

| Route | Profile / authority | Mean speed (m/s) | Cross-track RMS / max (m) | Speed RMS (m/s) | Altitude RMS (m) | Heading RMS (deg) | Result |
|---|---|---:|---:|---:|---:|---:|---|
| Right 30 m orbit | 5, E4 | 4.332 | 0.061 / 0.119 | 0.669 | 0.108 | 0.519 | One lap, speed miss |
| Rounded rectangle R65 | 5, E4 | 4.305 | 0.061 / 0.123 | 0.696 | 0.109 | 0.192 | Two laps, speed miss |
| Right 30 m orbit | 4 with 5.5 reference, E2 | 3.996 | 0.057 / 0.089 | 0.011 | 0.205 | 0.397 | One lap, meets 4 m/s tracking targets |
| Rounded rectangle R65 | 4 with 5.5 reference, E2 | 3.995 | 0.055 / 0.100 | 0.047 | 0.192 | 0.155 | Two laps, meets 4 m/s tracking targets |

Orbit statistics use settled windows; rectangles use the complete tracking window, including curvature transitions. The R65 route was the unchanged common mission. Both rectangle runs recorded 15 segment entries and two lap events. The minimum ground speed within 2 s of joins was 4.251 m/s for E4 and 3.993 m/s for E2. The E4 orbit's settled peak realized tilt was 17.547°, with GPS-derived acceleration magnitude p95 0.640 m/s², close to the centripetal component at the realized speed. The E2 4 m/s rectangle used 2.946 m/s² p95 demand, leaving room under the predeclared 3.149 m/s² bound. Its largest horizontal braking displacement was about 13.87 m, and the E4 5 m/s-request rectangle's was 16.29 m.

The live E2 cancellation started from 4.285 m/s at 60.128 simulated seconds. It returned 130 at 68.584 s after a 15.80 m horizontal displacement and final speed of 0.057 m/s. The aircraft reached hold with zero horizontal reference. This exercised the existing native ownership lifecycle at the higher demonstrated speed. The previous independent heartbeat monitor, source freshness handling and ROS isolation remain in that same native mode.

### Unified comparison

At identical E4 authority and on the same 5 m/s northbound mission, the unified cascade held its internal demand at 5.5 m/s and realized **4.060 m/s** over the last available 9.992 s of active cruise. This is an exploratory interval because the unchanged time-reference lead guard ended cruise early. The unified and velocity branches were compared at the same requested speed and authority, while their realized speeds differed. The unified branch aborted with 86.021 m scheduled and 71.014 m physically committed, came to hold, and returned 1 at 79.704 s. The unified altitude RMS was approximately 0.084 m. Neither the XY clamp nor the tilt clamp was active in the analyzed cruise window, and 2.883 m/s² mean acceleration demand was consistent with the lower unified velocity gain. Straight-flight acceleration feedforward is zero during constant cruise. The 5 m/s unified curve was deferred after the straight failed its speed and lead criteria.

## Run and reproduce

Use the installed Webots and ROS Jazzy workspace from the repository root.

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
export PYTHONPATH="src/webot_package:$PYTHONPATH"
export PYTHONDONTWRITEBYTECODE=1
d=docs/vslam-mission-a4c
a=docs/vslam-mission-a4a
e=docs/contracts/examples
out=/tmp/mission-a4c
mkdir -p "$out"
fly() {
  local key=$1 mission=$2 profile=$3
  shift 3
  python3 -m webot_package.multirotor_webots --authority --mission "$mission" \
    --profile "$profile" --log "$out/$key.jsonl" "$@"
}
p4="$e/mc-fixed.profile.json"
p5="$d/mc-5.profile.json"
wide="$d/mc-4-wide.profile.json"
north="$d/north-authority.mission.json"
orbit="$a/right30.mission.json"
rectangle="$e/earth-rectangle.mission.json"
e2=(--experimental-speed --max-tilt-deg 20 --max-horizontal-accel 3.5)
e4=(--experimental-speed --max-tilt-deg 30 --max-horizontal-accel 5.5)
fly baseline "$a/north.mission.json" "$p4"
for config in 'E0 12 2.5' 'E1 15 2.5' 'E2 20 3.5' 'E3 25 4.5' 'E4 30 5.5'; do
  read -r label tilt accel <<<"$config"
  limits=(--max-tilt-deg "$tilt" --max-horizontal-accel "$accel")
  fly "$label-4" "$north" "$p4" "${limits[@]}"
  fly "$label-5" "$north" "$p5" --experimental-speed "${limits[@]}"
done
fly orbit5 "$orbit" "$p5" "${e4[@]}" --render --images "$out/images" --capture-at 45
fly orbit4 "$orbit" "$wide" "${e2[@]}"
fly rectangle4 "$rectangle" "$wide" "${e2[@]}"
fly rectangle5 "$rectangle" "$p5" "${e4[@]}"
fly north5-unified "$north" "$p5" --executor unified "${e4[@]}"
fly north5-visual "$north" "$p5" "${e2[@]}" --render --images "$out/images" --capture-at 60
python3 tools/analysis/validate_mission_a4c.py "$out" --plots "$out/plots"
```

For cancellation, run the E2 northbound 5 m/s-request fixture in realtime with log key `cancelled` and interrupt during its steady plateau. The unified northbound command returns 1 at the unchanged lead guard.

## Plots and viewport evidence

- [Authority sweep against tilt and effective acceleration](plots/authority-sweep.svg)
- [E0 straight telemetry](plots/baseline-time.svg) · [E2 5 m/s-request telemetry](plots/E2-5-time.svg) · [E4 5 m/s-request telemetry](plots/E4-5-time.svg) · [E4 unified telemetry](plots/north5-unified-time.svg)
- [E4 orbit trajectory](plots/orbit5-trajectory.svg) · [E4 rectangle trajectory](plots/rectangle5-trajectory.svg) · [E4 rectangle full-flight telemetry](plots/rectangle5-time.svg)
- [E2 orbit trajectory](plots/orbit4-trajectory.svg) · [E2 rectangle trajectory](plots/rectangle4-trajectory.svg) · [E2 rectangle full-flight telemetry](plots/rectangle4-time.svg) · [Cancellation telemetry](plots/cancelled-time.svg)
- [Numerical summary with RMS, p95, maxima, timing, saturation and command data](runtime-summary.txt)

| Northbound E2 from 60 s | Right orbit E4 from 45 s |
|---|---|
| ![Actual Webots northbound viewport](screenshots/north.jpg) | ![Actual Webots right orbit viewport](screenshots/orbit.jpg) |

The dark inset is the inactive vehicle camera panel. Numerical evidence comes from native physics observations and controller telemetry. Requested acceleration and the equivalent requested tilt are reconstructed from the control reference, measurements and existing equations. Limited acceleration, slewed target attitude, collective and commanded motor targets are recorded by the driver; actual acceleration is GPS-differenced.

## Regressions and changed files

All **169 selected tests** passed, including the 162 A4b tests and seven new validation, ownership, propagation, default and metadata tests. Standard Earth ROS waypoint regression completed all three unified requests at the previously passing 4 m relative altitude, and the legacy executor completed its three-waypoint 1 m relative-altitude out-and-back. The earlier legacy 4 m-altitude settling issue remains unresolved. The native A4a baseline reproduced exactly. Fixed-wing, common contracts, geometry, Zaca, world assets and SLAM implementations were outside the change.

- Added [horizontal authority configuration](../../src/webot_package/webot_package/multirotor_authority.py), [focused tests](../../src/webot_package/test/test_multirotor_authority.py) and [runtime analysis](../../tools/analysis/validate_mission_a4c.py).
- Modified [native launcher](../../src/webot_package/webot_package/multirotor_webots.py), [multirotor preflight](../../src/webot_package/webot_package/multirotor_guidance.py), [Mavic driver](../../src/webot_package/webot_package/webot_robot_driver.py) and [unified cascade parameter plumbing](../../src/webot_package/webot_package/unified_position_control.py).
- Added this report, [criteria](ACCEPTANCE.md), [extended north route](north-authority.mission.json), [5 m/s profile](mc-5.profile.json), [4 m/s wide-reference profile](mc-4-wide.profile.json), the numerical summary, SVGs and two Webots captures in this directory.

**NO-GO for a 5 m/s A5 flight envelope.** The E2 4 m/s results support lower-speed spatial tracking under experimental settings. A separate bounded investigation should evaluate reference headroom or steady-flight velocity feedback while preserving the physical authority envelope. The E4 results do not establish the aircraft's maximum physical speed beyond the tested command architecture.
