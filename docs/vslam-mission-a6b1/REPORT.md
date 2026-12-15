# VSLAM-MISSION-A6b.1 · Native altitude hold during stop and resume

**Outcome A. The translating vertical-command threshold and retained reference explain why the return-leg altitude error persists.** Both A6b failures reproduced at **0.531 m fixed-heading** and **0.529 m tangent-heading** altitude RMS. Each return resumed near the 45 m authored altitude, then descended as horizontal tilt increased. During the original cruise windows, the native controller kept its internal setpoint at about **45.251 m world-up**, rejected every outer vertical correction for reference integration, and maintained nearly zero vertical speed while flying about **0.53 m low**.

A second contributor is visible in the collective command. The translating aircraft banked or pitched to a combined tilt near **19.5°** while its collective compensation used the **12°** default ceiling, even though the active horizontal profile allowed **25°**. The vertical feedback therefore carried a sustained internal tracking error of approximately **0.78 m**. The evidence supports an interaction between tilt compensation and reference integration. It rules out an altitude reset at resumption and a heading reversal as necessary causes. Recommend testing one scoped compensation change in **A6b.2**, with the original altitude acceptance still open and A6c still gated.

## Native vertical-control path

| Stage | Verified source behavior |
|---|---|
| Mission and navigation | The compiled block supplies its constant world-up Z. The native tick adapter reads absolute GPS ENU position and vertical speed. Mixed block resumption reconstructs guidance from the next block's entry and preserves the same driver instance. Preflight requires the same altitude across all blocks and stationary points. [Guidance](../../src/webot_package/webot_package/multirotor_guidance.py#L129) · [Mixed resumption](../../src/webot_package/webot_package/multirotor_mixed.py#L159) |
| Outer correction | Every ordinary lifecycle phase uses `climb = clip(0.8 * (z_mission - z_GPS), ±1.6)` in m/s. `TickReference` passes it directly as `Twist.linear.z`. The phase can affect measured motion and attitude. It does not select a different vertical gain. [Guidance tick](../../src/webot_package/webot_package/multirotor_guidance.py#L197) · [Native adapter](../../src/webot_package/webot_package/multirotor_webots.py#L78) |
| Native coordinates and state | The driver subtracts the first GPS world-up value to form a spawn-relative coordinate. The internal Z reference starts at 1 m relative to that origin. Driver initialization happens once. The first origin in every tested run was 15.69937216 m world-up. [Driver initialization](../../src/webot_package/webot_package/webot_robot_driver.py#L319) · [Coordinate conversion](../../src/webot_package/webot_package/webot_robot_driver.py#L860) |
| Vertical mode | Above 0.2 m spawn-relative, hold uses hysteresis. While already in hold it continues for `abs(vz_cmd) < 0.55` or for horizontal command L1 above 0.10 m/s and `abs(vz_cmd) < 1.0`. Entry thresholds are 0.30 m/s, or 0.70 m/s with horizontal command L1 above 0.20 m/s. On entry to hold, the existing driver clamps the old reference into measured relative altitude −0.05 to +0.20 m. These branches are based on commands and state. [Mode and latch](../../src/webot_package/webot_package/webot_robot_driver.py#L1065) |
| Reference integration | In hold with horizontal command L1 above 0.10 m/s, the driver integrates `vz_cmd * dt` only when `abs(vz_cmd) >= 0.45` m/s. At smaller horizontal commands it integrates all values. Climb mode integrates `1.35 * vz_cmd * dt`. Hold lead is 4 m, with a one-sided upper lead clamp in translating hold and a 1 m lift floor. Climb lead is `clip(0.6 + 0.9 * abs(vz_cmd), 0.6, 2.2)` m with the existing two-sided bounds. The 0.45 threshold suppresses the setpoint increment, distinct from mode selection. [Reference update](../../src/webot_package/webot_package/webot_robot_driver.py#L1073) |
| Feedback and actuator request | Hold uses `2.5 * (z_ref_relative - z_relative) - 1.5 * vz`. Climb uses 3.0 and 0.45 respectively. The driver adds the vertical feedback to its 68.5 rad/s native hover term and scales the sum by `1 / sqrt(max(cos(roll) * cos(pitch), cos(12°)))`. The call passes measured attitude and omits the active experimental tilt bound. Mixer differentials then produce signed motor API speed targets. Webots supplies the next GPS and IMU observations. [Feedback](../../src/webot_package/webot_package/webot_robot_driver.py#L1125) · [Compensation helper](../../src/webot_package/webot_package/webot_robot_driver.py#L200) · [Collective and mixer](../../src/webot_package/webot_package/webot_robot_driver.py#L1187) |

## Diagnostic instrumentation and isolation

The optional `--altitude-diagnostics` flag is available through the common launcher and the dedicated native velocity launcher. Each additive `altitude` row joins to the original native `tick` by tick ID and simulation time. The driver emits its snapshot after sending the motor API targets. The sample contains the actual pre-update, post-latch, post-integration and final internal altitude state, the hold mode before and after the decision, update reason, delivered command, feedback terms and collective and motor requests. The original tick supplies phase and transition events, source position and velocity, roll, pitch, yaw and yaw rate. The diagnostic row supplies active block, source item, mission altitude and raw/limited correction. The terminal hold and rejected/stale ticks do not carry a normal altitude sample.

GPS/IMU quantities are measured in simulation. World-up internal reference is reconstructed from the logged relative reference plus origin. Combined tilt and horizontal and vertical accelerations are derived from measured attitude and differences of GPS velocities at 8 ms. The reported tilt factor is recomputed from the same deterministic helper inputs. The motor values are controller requests in rad/s, with their API maxima for comparison. No actual motor speed, rotor thrust, aerodynamic force or saturation inside Webots is inferred from the API targets.

All five instrumented flights completed using `mc-continuous`, the original Earth world and physical Mavic with SLAM disabled. The fixed-heading run with diagnostics off matched all **10,164** original A6b JSONL records byte-for-byte. Removing only additive altitude rows, the instrumented fixed and tangent traces matched **10,164** and **11,194** records respectively. The passing mixed control matched its original **13,031** records. This covers state, commands, timing, events and metadata. The **201** A6b regression tests and one new diagnostic-isolation/stale-tick test passed.

## Reproduced measurements

All missions use 45 m world-up. The out-and-back JSON contains two **70.71 m** diagonal legs. The approximate 45 m length in the brief understates the compiled leg distance. The same length, positions and sampling windows were preserved. Cruise uses the original A6b tracking window from 10 simulated seconds after block entry until explicit approach, except that composite outbound cruise retains the full tracking interval.

| Experiment and evaluated block | Cruise window (sim s) | Z bias / RMS (m) | World-up internal reference (m) | Mean internal error (m) | Mean absolute command (m/s) | Integration blocked / updates |
|---|---|---:|---:|---:|---:|---:|
| E0 fixed outbound | 43.048–46.208 | −0.496 / 0.496 | 45.285 | 0.781 | 0.396 | 100% / 0 |
| E0 fixed return | 67.504–70.808 | −0.531 / 0.531 | 45.251 | 0.781 | 0.425 | 100% / 0 |
| E1 tangent outbound | 43.208–46.368 | −0.490 / 0.490 | 45.290 | 0.780 | 0.392 | 100% / 0 |
| E1 tangent return | 76.096–79.256 | −0.529 / 0.529 | 45.251 | 0.780 | 0.423 | 100% / 0 |
| E2 same direction after hover | 77.864–85.680 | −0.519 / 0.519 | 45.259 | 0.778 | 0.416 | 100% / 0 |
| E3 uninterrupted | 33.776–41.536 | −0.077 / 0.077 | 45.702 | 0.779 | 0.062 | 100% / 0 |
| E4 passing mixed resume | 89.616–97.160 | −0.256 / 0.303 | 45.305–45.619 | 0.861 | 0.205 | 90.9% / 86 |

| Return transition | Fixed Z / Vz / internal Z (m, m/s, m) | Tangent Z / Vz / internal Z (m, m/s, m) |
|---|---:|---:|
| Initial altitude acquisition complete | 45.394 / −0.384 / 44.357 | 45.394 / −0.384 / 44.357 |
| Outbound endpoint capture begins | 45.036 / −0.010 / 45.285 | 45.042 / −0.009 / 45.290 |
| Outbound stop completes | 45.020 / −0.006 / 45.265 | 45.024 / −0.009 / 45.264 |
| Return heading ready and block starts | 45.013 / −0.009 / 45.251 | 45.006 / −0.007 / 45.251 |
| Return acceleration-phase minimum | 44.664 at +5.656 s | 44.646 at +5.712 s |
| Return minimum in first 10 s | 44.494 at +9.992 s | 44.495 at +9.992 s |

Reference changes during heading preparation were ordinary integrated corrections at low horizontal command. On the outgoing tick where the next block entered, the largest pre/post setpoint change was under 0.1 mm in either failing return. The next translating ticks kept that reference constant. Return acceleration lost **0.349 m** fixed and **0.360 m** tangent by the minima of the explicit acceleration phase. The loss increased to **0.519 m** and **0.511 m** by the end of the first 10 seconds. Return cruise vertical speed RMS was below **0.017 m/s** in both cases. Detailed phase windows, boundary values, vertical speed, acceleration, collective demand and motor-target maxima are in the [runtime summary](runtime-summary.txt).

## Origin and persistence

1. **The descent starts during acceleration.** At the return entry the aircraft was level enough to satisfy the stationary gate and within 0.013 m of the mission altitude. As translation developed, combined tilt exceeded 12°. The native collective compensation stopped increasing at **1.01111**, while measured tilt near 19.5° corresponds to a factor near **1.030**. At the observed ~71.24 rad/s collective target, the difference is equivalent to approximately **0.516–0.517 m** of hold-P tracking error at the same collective target. This is a derived balance calculation using the implemented model. It does not predict flight behavior under a change in compensation.
2. **The descent settles at a tilted equilibrium.** The internal hold error is sizeable, about **+0.78 m**, even as vertical speed tends toward zero. Its proportional term adds about **1.95 rad/s** in the stable samples. The motor API targets used about 12.4% of their specified maximum during the failing windows. This supports a feedback equilibrium with capped compensation and offers no evidence of motor API saturation. It does not establish the physical thrust reserve.
3. **The translating gate blocks mission-level recovery.** A setpoint around **45.251 m** minus the observed **0.780–0.781 m** inner tracking error yields **44.470–44.471 m**. The remaining mission error produces a **0.423–0.425 m/s** mean command, below the **0.45 m/s** integration threshold on every cruise tick. The logged pre-latch, integrated and final reference remained equal. The theoretical suppressed mission error extends up to **0.5625 m** at the existing gain. This is a bound on the outer deadband, not a prediction that the result always equals 0.5625 m.
4. **The comparisons distinguish resumption from reversal and explain the passing run.** E2 used an eight-second hold and resumed the same straight direction and fixed heading. It reproduced the low plateau. E3 used the same first-leg direction, heading and speed without a stop. It exhibited almost the same internal error but froze a **45.702 m** reference after takeoff and entry transients, so its actual altitude stayed much closer to 45 m. Its initial vertical state and reference differed from the resumed cases. E4 passed after its initial resumed dip drove the command over 0.45 m/s. It recorded 86 original-window setpoint increments and none after 90.296 s within that cruise window. The resulting higher retained reference coincided with physical altitude recovery.

A6b's threshold hypothesis is confirmed by the direct driver state. Heading prep affects timing and small normal integrations but creates no setpoint reset. The traces and compensation equation explain a sustained tilt contribution as well as an acceleration transient. Actual rotor thrust and the counterfactual response to a compensation change remain unmeasured.

## Assessment for A6b.2

| Candidate | Existing interface and scope | Expected benefit and regression risk |
|---|---|---|
| Use the resolved native tilt bound for collective compensation | The existing helper already accepts a tilt bound. The native velocity call could pass the resolved authority bound for explicit experimental configurations. | Addresses the observed ~0.52 m equivalent collective deficit without changing the deadband or reference semantics. Changes collective commands at high tilt and can affect altitude transients, settling, approach and continuous turns. Preserve default and ROS settings. |
| Maintain the authored mission altitude as a direct internal reference | The native velocity interface passes a vertical correction through `Twist.linear.z`. It has no direct absolute Z setter. A scoped new controller interface would be necessary. | Aligns stored and authored coordinates but leaves the measured tilt-dependent internal error. Assigning world-up 45 m directly would lower the retained setpoint by about 0.25 m in both failures. It could worsen the bias with the current collective cap and bypass continuity rules. |
| Change the translating integration threshold for native missions | A scoped threshold of at most **0.400 m/s** is necessary for a 0.500 m error to reach the gate at the current gain. This is a mathematical bound, not a selected setting. | Allows the outer correction to raise the reference during tilt. Leaves the compensation discrepancy and introduces potential integration chatter, vertical overshoot and different stationary transients. Evaluate only if alignment of the compensation limit leaves a residual outside tolerance. |
| Correct only the stationary-to-moving reference | There was no reference reset or anomalous increment at resumption. Existing pre-resumption values follow the same integration rules as stationary flight elsewhere. | No observed lifecycle defect to repair. A local bias or reset would hide the general translating issue and risk discontinuity at moving entry. |

For A6b.2, isolate the first candidate and repeat E0, E1 and E3 with the same acceptance windows. Compare high-tilt collective, vertical reference and altitude against these logs before considering a threshold change. Include the passing mixed control, stationary validity and single-block default parity when validating the change. No corrective option was implemented in A6b.1.

## Plots and reproduction

[Fixed-heading return diagnosis](plots/fixed-altitude.svg) · [Tangent-heading return diagnosis](plots/tangent-altitude.svg) · [Fixed initial and resumed acceleration](plots/fixed-acceleration.svg) · [Tangent initial and resumed acceleration](plots/tangent-acceleration.svg)

From the repository root with Webots on `PATH`:

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
export PYTHONPATH="src/webot_package:$PYTHONPATH"
o=/tmp/mission-a6b1
d=docs/vslam-mission-a6b
a=docs/vslam-mission-a6b1
fixed=docs/vslam-mission-a4d/h3.profile.json
tangent=docs/vslam-mission-a5/tangent-5.profile.json
mkdir -p "$o"
fly() {
  local name=$1 mission=$2 profile=$3
  shift 3
  python3 -m webot_package.mission_runner --mission "$mission" --profile "$profile" \
    --configuration mc-continuous --mode fast --log "$o/$name.jsonl" "$@"
}
fly fixed-off "$d/out-and-back.mission.json" "$fixed"
fly fixed "$d/out-and-back.mission.json" "$fixed" --altitude-diagnostics
fly tangent "$d/out-and-back.mission.json" "$tangent" --altitude-diagnostics
fly hold-resume "$a/straight-hold-resume.mission.json" "$fixed" --altitude-diagnostics
fly uninterrupted "$a/straight-uninterrupted.mission.json" "$fixed" --altitude-diagnostics
fly mixed-control "$d/mixed-resume.mission.json" "$tangent" --altitude-diagnostics
diff "$o/fixed-off.jsonl" <(sed '/^{"record":"altitude",/d' "$o/fixed.jsonl")
python3 tools/analysis/validate_mission_a6b1.py "$o" --plots "$o/plots" > "$o/summary.txt"
# Add --baseline /tmp/mission-a6b to verify against the original A6b campaign logs if available.
```

Changed `mission_runner.py`, `multirotor_guidance.py`, `multirotor_webots.py` and `webot_robot_driver.py` under `src/webot_package/webot_package`, plus `src/webot_package/test/test_multirotor_guidance.py`. Added `tools/analysis/validate_mission_a6b1.py` and this directory's report, runtime summary, four SVGs and two V1 comparison fixtures.
