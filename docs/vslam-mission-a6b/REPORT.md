# VSLAM-MISSION-A6b · Native multirotor stop, hover and resume

**Closure update.** A6b.2 resolved both altitude acceptance failures and passed the complete nine-fixture campaign. [Corrective evidence and decision](../vslam-mission-a6b2/REPORT.md)

**Mixed-action lifecycle validated in Webots. Full acceptance remains open. NO-GO for MISSION-A6c under the prescribed gate.** All nine representative flights completed their authored actions. Both heading policies stopped and resumed, the tangent policy physically aligned for 180° reversals, and all measured stops had zero directed endpoint overshoot at the reported precision. The 45 m out-and-back return legs measured **0.531 m fixed-heading and 0.529 m tangent-heading altitude RMS** against a limit of **0.500 m**. This is a moving-flight altitude miss. Outcomes B–E in the brief describe other failure modes, so none fits the observed result. Treat A6b as partial against the full acceptance gate. The smallest follow-up is to characterize the existing native vertical-hold response during resumed acceleration at the two reversal headings.

## Compiled contract and runtime ownership

The V1 compiler already emits ordered `Path` and `Boundary` entries. Consecutive waypoints can compile to a line with an incoming source identity. Explicit stops flush the moving block, and hover compiles with its explicit `at` coordinates and authored seconds. The compiler checks geographical joins and rejects implicit repositioning. Closed sections retain their lap gates. Mixed preflight validates the actual compiled geometry across all blocks and stationary positions, using the audited Earth footprint, curvature allowance and constant world-up altitude from 35 to 75 m. A mission needs at least one moving block. The minimum mixed block length is 3 m.

An ordinary native velocity mission still constructs the existing single-block `Guidance`. A mixed plan constructs the multirotor-specific `MixedGuidance` lifecycle. It reuses the directed projection, cross-track correction, physical yaw feedback, altitude command and horizontal reference slew. The same native Webots driver supplies both observation and command application at 8 ms simulation steps. The common launcher forwards preflight, manifest, native log and process status. Its dry-run lists ordered item identities, counts, moving distance, authored hover seconds and heading policy. Direct and unified entry points share native validation. The fixed-wing and unified-reference executors each rejected the stop waypoint with exit 2. The canonical home-relative out-and-back also received an explicit registration error. The tested variant keeps its source IDs and XY geometry with an explicit 45 m world-up altitude.

## Motion and stationary actions

For a block followed by a stationary action, the active tangential target is `min(v_cruise, sqrt(2 * 0.55 * remaining_path_m))` in m/s. At 5 m/s this first limits the reference around 22.73 m remaining. The 0.55 m/s² estimate allows margin against the A4e stop-equivalent estimate of 0.84 m/s² from 14.94 m of terminal displacement. Physical deceleration is a separate measurement. On entry to approach the executor clears the longitudinal cruise trim and disables integration for that approach. Reference vector slew remains 1.30 m/s² in the named configuration. Within 1 m of committed distance remaining the executor captures the actual authored point using horizontal position feedback of 0.6/s capped at 1.2 m/s. The existing reference-vector slew and native altitude control still apply.

The stationary gate requires continuous validity for 1 s. Maximum errors are 0.5 m in XY and Z, 0.15 m/s in horizontal and vertical speeds, and 3° in heading. Capture commits the preceding block, then the stop completes or the hover clock starts. Hover resets its entire valid interval after an invalid tick, re-earns the one-second gate, and has a bounded recovery window. Settling and heading preparation have separate 25 s timeouts. Hover has a 25 s recovery allowance plus authored duration after its first start. Consecutive actions at the same point verify their own stationary dwell using the same position command, with zero intervening moving blocks. Final explicit actions complete before terminal hold and exit. A final moving block without a stationary boundary uses the established directed endpoint and terminal brake.

The follower resets local projection and lap gates, speed trim and ramp timing when it resumes. Cumulative moving distance advances only with committed path distance. The simulator clock, physical aircraft and applied command slew continue across blocks. Fixed heading carries the authored absolute ENU reference through each phase. Tangent heading uses the active path on approach and the endpoint tangent at capture, with geometric yaw feedforward off for stationary phases. After the last stationary action at a point, tangent heading uses the wrapped physical yaw loop to prepare the next directed tangent. Fixed-heading preparation verifies the stationary gate while preserving its heading. The 10 m fixture retained a 5 m/s authored cruise, had a 3.317 m/s initial envelope and reached 2.396 m/s measured. This is a distance-constrained leg.

## Measured flight results

Webots used the physical Mavic, audited Earth environment, native navigation, SLAM disabled and `mc-continuous`. Stop errors below refer to the capture-completion tick of moving blocks, including hover-only arrivals. Hover errors refer to each final uninterrupted hold interval. Continuous-time and trace diagnostics derive from 8 ms samples. [Predeclared acceptance](ACCEPTANCE.md) · [Runtime summary](runtime-summary.txt)

| Flight | Completion (sim s) | Arrival XY error (m) | Valid hover time (s) | Notable evidence |
|---|---:|---:|---:|---|
| Straight stop, fixed | 51.256 | 0.200 | — | 2.344 s local settle |
| Straight stop and hover, fixed | 67.184 | 0.200 | 5.000 | Two resets, peak valid XY/Z error 0.104/0.199 m |
| Out-and-back, fixed | 81.296 | 0.089 / 0.235 | — | Absolute heading retained |
| Out-and-back, tangent | 89.536 | 0.090 / 0.089 | — | 9.440 s reversal, 0.204° residual |
| Orbit and inspect, tangent | 147.040 | 0.089 | 8.000 | One lap, existing 25 m tangent exit, peak valid XY/Z error 0.102/0.065 m |
| Straight, arc, hover and resume, fixed | 99.264 | 0.193 | 5.000 | One reset, peak valid XY/Z error 0.105/0.220 m |
| Straight, arc, hover and resume, tangent | 104.232 | 0.084 | 5.000 | 9.440 s reversal after hover, 0.207° residual, peak valid XY/Z error 0.103/0.217 m |
| Multiple actions, fixed | 88.536 | 0.199 / 0.089 | 5.000 / 3.000 | Independent clocks at distinct points |
| 10 m leg, fixed | 41.872 | 0.197 | — | Full block completed under the approach envelope |

The straight flight entered approach at 22.707 m and 4.998 m/s. Measured speed dropped to 0.992 m/s before capture, corresponding to 0.498 m/s² mean deceleration, as the applied reference magnitude went from 6.402 to 1.053 m/s. Local capture began at 89.003 m of the 90 m path. No tested capture crossed its directed endpoint. Capture settling took 2.296–2.408 s, with XY speed at completion at most 0.024 m/s and absolute altitude error at most 0.449 m. No run needed directed backward overshoot recovery. Hover resets occurred during transient vertical motion, and re-qualification completed before the bounded timeout. The longest reset-to-restart interval was about 3.576 simulated seconds in the straight hover. Each completed hold duration matched its authored time to within one simulation tick.

The composite tangent block included its ordinary straight-to-arc join in the tracking window. Its RMS cross-track, speed and altitude errors were 0.029 m, 0.265 m/s and 0.143 m. Heading RMS was 1.44°, body velocity angle RMS was 1.44°, and lateral velocity RMS was 0.126 m/s. All evaluated tangent-heading samples above the 2 m/s speed floor were forward-moving. The measured out-and-back return altitude offsets remained about 0.53 m below target in the declared short cruise windows. The source code shows the existing translating altitude loop ignores climb corrections below 0.45 m/s, corresponding to 0.5625 m with the current 0.8/s command gain. That deadband is consistent with the measured offset. The internal vertical setpoint was outside the telemetry collected here, so this remains an explanation to verify. Neither the altitude controller nor the nominal cruise guidance was retuned.

[Actual and authored trajectory, endpoint detail and approach envelope](plots/mixed-trajectory.svg) · [Speed, trim, hover position and altitude, reversal heading and lifecycle timeline](plots/mixed-timeline.svg)

## Cancellation, failure and repeatability

SIGTERM sent through the common launcher during an active hover and during approach returned 130. The respective terminal times were 71.096 and 58.440 simulation seconds. Both cases reached hold with zero horizontal command, recorded no completed hover or second moving block, and had no remaining process with the run's native staging marker. Injecting a stale navigation tick into mixed tracking returned 1 at 33.168 s. All 377 fault and fault-braking records requested zero translation and zero yaw. The same stale, producer failure and controller heartbeat paths remain native.

The tangent hover/resume fast repeat was byte-identical over the full log. Realtime pacing produced identical tick records and terminal, with metadata differing only in pacing mode. These traces contain 13,029 ticks each, a single altitude acquisition and continuous tick and command timing across the resumed block.

The single-block Earth rectangle was rerun under fixed and tangent profiles through the common launcher. Both full native log files were byte-identical to the pre-A6b direct baseline from A6a, including 49,766 fixed-heading and 49,772 tangent-heading tick records. All 201 selected tests passed, including the 195 A6a regressions and six focused deterministic cases. The focused tests cover compiler ordering, envelope and trim, stationary gates, restart semantics, action progression, tangent and fixed reversal, cancellation and timeout.

## Reproduction

From repository root, with Webots on `PATH`:

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
export PYTHONPATH="src/webot_package:$PYTHONPATH"
o=/tmp/vslam-a6b
mkdir -p "$o"
d=docs/vslam-mission-a6b
c=docs/contracts/examples
fixed=docs/vslam-mission-a4d/h3.profile.json
tangent=docs/vslam-mission-a5/tangent-5.profile.json
run() { python3 -m webot_package.mission_runner "$@"; }
fly() {
  run --mission "$2" --profile "$3" --configuration mc-continuous \
    --mode "${4:-fast}" --log "$o/$1.jsonl"
}

run --mission "$d/mixed-resume.mission.json" --profile "$tangent" \
  --configuration mc-continuous --log "$o/mixed-tangent.jsonl" --dry-run
fly straight-stop "$d/straight-stop.mission.json" "$fixed"
fly straight-hover "$d/straight-hover.mission.json" "$fixed"
fly out-fixed "$d/out-and-back.mission.json" "$fixed"
fly out-tangent "$d/out-and-back.mission.json" "$tangent"
fly orbit "$c/orbit-and-inspect.mission.json" "$tangent"
fly mixed-fixed "$d/mixed-resume.mission.json" "$fixed"
fly mixed-tangent "$d/mixed-resume.mission.json" "$tangent"
fly multi "$d/multiple-actions.mission.json" "$fixed"
fly short "$d/short-leg.mission.json" "$fixed"
fly mixed-repeat "$d/mixed-resume.mission.json" "$tangent"
fly mixed-realtime "$d/mixed-resume.mission.json" "$tangent" realtime
fly parity-fixed "$c/earth-rectangle.mission.json" "$fixed"
fly parity-tangent "$c/earth-rectangle.mission.json" "$tangent"
cmp "$o/mixed-tangent.jsonl" "$o/mixed-repeat.jsonl"
diff <(tail -n +2 "$o/mixed-tangent.jsonl") <(tail -n +2 "$o/mixed-realtime.jsonl")

run --mission "$d/straight-hover.mission.json" --profile "$c/fw-forward.profile.json" \
  --log "$o/reject-fw.jsonl" --dry-run
run --mission "$d/straight-hover.mission.json" \
  --profile docs/vslam-mission-a4a/mc-3.profile.json --executor unified \
  --configuration mc-unified --log "$o/reject-unified.jsonl" --dry-run

python3 -m webot_package.multirotor_webots \
  --mission "$d/mixed-resume.mission.json" --profile "$tangent" --mode fast \
  --log "$o/stale.jsonl" --experimental-speed --experimental-headroom \
  --max-tilt-deg 25 --max-horizontal-accel 4.5 --max-reference-slew-mps2 1.30 \
  --tangent-yaw-feedforward --inject-fault stale

python3 tools/analysis/validate_mission_a6b.py \
  "$o/"{straight-stop,straight-hover,out-fixed,out-tangent,orbit,mixed-fixed,mixed-tangent,multi,short}.jsonl \
  --plot-dir "$o/plots" --plot-mission "$d/mixed-resume.mission.json"
```

For cancellation, run the following once with `marker=hover_started` and again with `marker=approach_started`. Realtime pacing leaves a full wall-clock interval for signalling the launcher. The terminal log and manifest should both record cancelled with exit 130.

```bash
marker=hover_started
log="$o/cancel-$marker.jsonl"
python3 -m webot_package.mission_runner --mission "$d/mixed-resume.mission.json" \
  --profile "$tangent" --configuration mc-continuous --mode realtime --log "$log" &
pid=$!
while kill -0 "$pid" 2>/dev/null; do
  if grep -q "\"event\":\"$marker\"" "$log" 2>/dev/null; then
    kill -TERM "$pid"
    break
  fi
  sleep 0.05
done
wait "$pid"
test "$?" -eq 130
```

## Scope and files

Changed `multirotor_guidance.py`, `multirotor_webots.py` and `mission_runner.py` under `src/webot_package/webot_package`. Added `multirotor_mixed.py` there and `src/webot_package/test/test_multirotor_mixed.py`. Updated the unified mission guide and ADR. Added `tools/analysis/validate_mission_a6b.py` and this directory's acceptance plan, six V1 fixtures, runtime summary and two SVGs. The canonical orbit fixture is reused in place.

Validation covers constant-altitude motion and tested Earth paths at up to 5 m/s. Hover recovery can take longer than the authored hold when it has to requalify. The preflight lower bound of 3 m is a rejection boundary, with the 10 m case providing the shortest physical flight evidence in this campaign. Wind, altitude transitions, stationary-only execution and aircraft other than the existing native velocity Mavic are outside this validation.
