# VSLAM-MISSION-A6b.2 · Authority-consistent collective tilt compensation

**Outcome A. MISSION-A6b closed. GO for MISSION-A6c.** With the corrected bound, the original return-leg altitude RMS fell from **0.531 to 0.011 m** at fixed heading and from **0.529 to 0.010 m** at tangent heading. All nine original mixed-action fixtures and all three representative continuous-flight regressions passed. The conservative native log remained byte-identical to a fresh pre-correction flight. The uninterrupted straight and R30 orbit developed positive cruise biases of **0.442 m** and **0.413 m**, both within the existing 0.500 m RMS limit.

## Implementation and scope

The named `mc-continuous` configuration already resolves 25° horizontal tilt and 4.5 m/s² acceleration. The common launcher forwards these values using the same native options exposed by the dedicated launcher. Native preflight validates them through `HorizontalAuthority`, serializes that object into the child specification, and the Webots controller reconstructs it before initializing the driver. The driver's horizontal attitude conversion already uses the resolved `tilt_rad`. The legacy collective call used the helper default of 12° even when that horizontal limit was larger. [Configuration and validation](../../src/webot_package/webot_package/multirotor_authority.py) · [Native staging and controller](../../src/webot_package/webot_package/multirotor_webots.py)

The existing native velocity collective call now supplies the resolved tilt bound to the same helper, once, with measured roll and pitch. The helper still computes `1 / sqrt(max(cos(roll) * cos(pitch), cos(bound)))`. At the 12° default, explicitly passing the default bound produces the same value. Legacy ROS cannot inject the experiment authority because driver initialization rejects it without a native tick reference. The unified-reference cascade uses its existing separate collective calculation and returns before this velocity path. The velocity-path fallback also keeps 12° for native unified mode. Fixed wing has its own runtime. This validation included configuration and controller tests for those boundaries and a physical conservative native run. It did not repeat the legacy ROS flight campaign. [Driver](../../src/webot_package/webot_package/webot_robot_driver.py)

Altitude diagnostics now record the measured roll and pitch supplied to the helper, horizontal and compensation bounds in radians, and the actual factor and pre/post-compensation collective requests. Motor API targets are requests, and their reported speed limits do not measure physical thrust or reserve. C0 uncompensated collective is reconstructed by dividing the logged request by its logged factor. The selected tests cover default compatibility, the 0°, 10°, 12°, 19.5°, 25° and above-limit cases, mixed roll and pitch, continuity at the bound, and actual driver propagation for default, 20° and 25° authority. The 202 A6b.1 regressions and two added focused cases yielded **204 passed**.

## Controlled flight evidence

C0 is the original 25° horizontal authority and 12° compensation bound. C1 uses 25° for both. The original A6b.1 primary logs and a fresh C0 R30 run supplied the experimental baselines. The analysis checked exact C0/C1 native metadata equality for every primary comparison and the orbit, including input hashes, world hash, profile and authority. Pacing was fast in both cases. All runs used the audited Earth world, physical Mavic, native simulation-derived navigation, SLAM disabled and the existing 5 m/s experimental settings. Measurements use the original phase-relative cruise windows. Differences in absolute sample times reflect the corrected trajectory.

| Flight or evaluated block | C0 signed bias / RMS (m) | C1 signed bias / RMS (m) | C1 p95 / max absolute error (m) | C1 mean inner hold error (m) |
|---|---:|---:|---:|---:|
| Fixed-heading return | −0.531 / 0.531 | −0.011 / 0.011 | 0.0111 / 0.0111 | 0.2591 |
| Tangent-heading return | −0.529 / 0.529 | −0.010 / 0.010 | 0.0097 / 0.0097 | 0.2589 |
| Same-direction return after hover | −0.519 / 0.519 | −0.00052 / 0.00054 | 0.00061 / 0.00061 | 0.2590 |
| Uninterrupted straight | −0.077 / 0.077 | +0.442 / 0.442 | 0.4436 / 0.4436 | 0.2605 |
| Passing tangent mixed-flight return | −0.256 / 0.303 | −0.083 / 0.083 | 0.0827 / 0.0827 | 0.2590 |
| R30 tangent orbit | −0.150 / 0.150 | +0.413 / 0.413 | 0.4125 / 0.4125 | 0.2590 |

At approximately 19.46° mean combined return-leg tilt, the logged factor increased from 1.011109 to about 1.02985. Mean uncompensated collective fell from 70.46 to 69.15 rad/s as feedback error fell, while compensated collective remained close to 71.21 rad/s. The corrected fixed/tangent internal references were **45.248/45.249 m world-up**, within 0.003 m of their C0 values. The unchanged translating gate suppressed vertical reference integration on **100% of samples** in both corrected return cruise windows. Mean delivered correction fell from 0.425/0.423 to 0.00885/0.00771 m/s and the RMS vertical speed fell below 0.0001 m/s. The improvement therefore came from the applied compensation, with effectively the same retained reference and zero cruise updates.

The passing mixed-flight return had a different reference history. C0 accumulated 86 cruise reference updates after crossing the translating threshold. C1 retained a lower 45.176 m reference with zero cruise updates yet had a much smaller altitude error. The uninterrupted straight retained 45.702 m in both versions, and its cruise therefore shifted upward as the inner hold error decreased. The uninterrupted and orbit cruise traces showed stable positive offsets without sustained vertical oscillation in the declared windows. The unchanged threshold still permits up to 0.5625 m of outer error to go unintegrated at 0.8/s. This campaign establishes acceptance for the tested routes and configurations.

## Nine-fixture A6b closure

Altitude columns use the largest RMS among each fixture's declared cruise windows. The short block uses its distance-constrained envelope and has no cruise window. XY reports the largest error at completion of a moving block followed by a stationary action. Both C0 and C1 completed all authored actions.

| Fixture | C0 → C1 maximum cruise altitude RMS (m) | C0 → C1 arrival XY max (m) | C1 valid hover (s), resets | Acceptance C0 → C1 |
|---|---:|---:|---|---|
| Straight stop, fixed | 0.070 → 0.450 | 0.200 → 0.201 | — | Pass → Pass |
| Straight stop and hover, fixed | 0.070 → 0.450 | 0.200 → 0.201 | 5, two | Pass → Pass |
| Out-and-back, fixed | 0.531 → 0.025 | 0.235 → 0.236 | — | Altitude miss → Pass |
| Out-and-back, tangent | 0.529 → 0.031 | 0.090 → 0.090 | — | Altitude miss → Pass |
| Orbit and inspect, tangent | 0.447 → 0.455 | 0.089 → 0.090 | 8, two | Pass → Pass |
| Straight/arc/hover/resume, fixed | 0.236 → 0.384 | 0.193 → 0.191 | 5, one | Pass → Pass |
| Straight/arc/hover/resume, tangent | 0.303 → 0.383 | 0.084 → 0.085 | 5, zero | Pass → Pass |
| Multiple actions, fixed | 0.402 → 0.447 | 0.199 → 0.199 | 5 and 3, two total | Pass → Pass |
| 10 m leg, fixed | — | 0.197 → 0.197 | — | Pass → Pass |

For the out-and-back cases, the larger corrected RMS comes from the outbound window. Both corrected tangent windows had 100% forward motion under the A5 speed filter, with return motion angle RMS 0.0034° and lateral velocity RMS 0.00029 m/s. The tangent reversal took 9.440 s and ended 0.204° from the next tangent before acceleration. The stop-aware straight approach began with 22.692 m remaining compared with 22.707 m in C0. Its mean approach deceleration remained 0.498 m/s². Across the corrected fixtures, local capture-to-settle took **2.296–2.408 s**. Directed overshoot was zero to 0.001 m precision in the declared capture-to-settle interval. Completion samples satisfied the stationary bounds, including at most **0.236 m XY**, **0.451 m absolute Z error**, **0.024 m/s horizontal speed** and **0.105 m/s vertical speed**. Stops and hovers completed in authored order, with one mission completion and the expected lap and block totals.

The orbit and inspect fixture is the notable stationary difference. Its arrival altitude was 60.408 m at settle completion, and two subsequent hover gate interruptions extended terminal time from **147.040 to 154.648 s**. The final uninterrupted hold was exactly eight simulation seconds, with maximum valid XY/Z errors of 0.104/0.199 m. The passing tangent mixed flight retained zero hover resets and completed its 5 s hover; capture settle stayed at 2.400 s. No hover validity or timeout rule changed.

## Continuous regressions and runtime isolation

| Corrected flight | Laps | XTE RMS (m) | Speed RMS (m/s) | Altitude RMS (m) | Heading RMS (°) | Tangent velocity angle / lateral RMS |
|---|---:|---:|---:|---:|---:|---:|
| Right R30 tangent | 2 | 0.048 | 0.00005 | 0.413 | 2.844 | 2.804° / 0.245 m/s |
| R65 rectangle tangent | 2 | 0.023 | 0.069 | 0.453 | 1.010 | 1.007° / 0.088 m/s |
| R65 rectangle fixed | 2 | 0.058 | 0.070 | 0.453 | 0.296 | Fixed heading |

The R30 tracked a measured clockwise sweep of 719.406°. The tangent cases remained 100% forward-oriented in the assessed velocity samples. The minimum measured speed through the full rectangle tracking intervals was about 3.94 m/s at tracking entry, with no unintended stops. Settled minimum p95 reserves across the three routes were 0.541 m/s reference magnitude, 0.242 m/s² vector slew, 1.123 m/s normal correction, 0.846 m/s² acceleration, and 4.490° target tilt. None of the settled limiter occupancy fractions reached 1%.

The conservative eastbound run used `mc-conservative` and matched all **10,423** original JSONL records byte-for-byte. The corrected tangent mixed resume repeated byte-for-byte over **26,065** records including the new diagnostics. Cancellation during active hover returned 130 at 70.856 simulation seconds, established hold with zero horizontal command, and produced neither a false hover completion nor a resumed block. No process remained with that run's native staging marker. A stale native tick returned 1 at 33.168 s. All **377** fault and fault-braking records had zero translation and yaw requests.

[Full runtime measurements and gate results](runtime-summary.txt) · [Fixed return comparison](plots/fixed.svg) · [Tangent return comparison](plots/tangent.svg) · [Uninterrupted straight](plots/uninterrupted.svg) · [R30 orbit](plots/orbit.svg) · [Passing mixed control](plots/mixed-control.svg)

## Reproduction

Run from the repository root with Webots on `PATH`. The C0 fresh baseline used a copy of the pre-change source package at `/tmp/mission-a6b2/source`; `/tmp/mission-a6b1` holds the preceding primary campaign logs and `/tmp/mission-a6b` holds the original mixed acceptance logs. Keep the pre-correction package as a separate source tree when rebuilding C0; a flight-mode toggle is unnecessary.

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
export PYTHONPATH="src/webot_package:$PYTHONPATH"
o=/tmp/mission-a6b2
mkdir -p "$o"/{c0,c1}
a=docs/vslam-mission-a6b
b=docs/vslam-mission-a6b1
c=docs/contracts/examples
fixed=docs/vslam-mission-a4d/h3.profile.json
tangent=docs/vslam-mission-a5/tangent-5.profile.json
orbit=docs/vslam-mission-a4e/right30-two-laps.mission.json
east=docs/vslam-mission-a4a/east.mission.json
slow=docs/vslam-mission-a4a/mc-3.profile.json
fly() {
  local out=$1 mission=$2 profile=$3
  shift 3
  python3 -m webot_package.mission_runner --mission "$mission" --profile "$profile" \
    --mode fast --log "$out" "$@"
}
experimental() {
  fly "$o/c1/$1.jsonl" "$2" "$3" --configuration mc-continuous --altitude-diagnostics
}
(
  export PYTHONPATH="$o/source:$PYTHONPATH"
  fly "$o/c0/conservative.jsonl" "$east" "$slow" --configuration mc-conservative
  fly "$o/c0/orbit.jsonl" "$orbit" "$tangent" --configuration mc-continuous --altitude-diagnostics
)

experimental fixed "$a/out-and-back.mission.json" "$fixed"
experimental tangent "$a/out-and-back.mission.json" "$tangent"
experimental hold-resume "$b/straight-hold-resume.mission.json" "$fixed"
experimental uninterrupted "$b/straight-uninterrupted.mission.json" "$fixed"
experimental mixed-control "$a/mixed-resume.mission.json" "$tangent"
experimental straight-stop "$a/straight-stop.mission.json" "$fixed"
experimental straight-hover "$a/straight-hover.mission.json" "$fixed"
experimental orbit-hover "$c/orbit-and-inspect.mission.json" "$tangent"
experimental mixed-fixed "$a/mixed-resume.mission.json" "$fixed"
experimental multi "$a/multiple-actions.mission.json" "$fixed"
experimental short "$a/short-leg.mission.json" "$fixed"
experimental mixed-repeat "$a/mixed-resume.mission.json" "$tangent"
cmp "$o/c1/mixed-control.jsonl" "$o/c1/mixed-repeat.jsonl"
fly "$o/c1/conservative.jsonl" "$east" "$slow" --configuration mc-conservative
cmp "$o/c0/conservative.jsonl" "$o/c1/conservative.jsonl"

# Direct invocation uses the exact mc-continuous authority and also records A4e reserve telemetry.
authority=(--experimental-speed --experimental-headroom --max-tilt-deg 25
  --max-horizontal-accel 4.5 --max-reference-slew-mps2 1.30 --altitude-diagnostics)
direct() {
  local name=$1 mission=$2 profile=$3
  shift 3
  python3 -m webot_package.multirotor_webots --mission "$mission" --profile "$profile" \
    --mode fast --log "$o/c1/$name.jsonl" "${authority[@]}" "$@"
}
direct orbit "$orbit" "$tangent" --tangent-yaw-feedforward --authority
direct rectangle-tangent "$c/earth-rectangle.mission.json" "$tangent" --tangent-yaw-feedforward --authority
direct rectangle-fixed "$c/earth-rectangle.mission.json" "$fixed" --authority
direct stale "$a/mixed-resume.mission.json" "$tangent" --tangent-yaw-feedforward --inject-fault stale
python3 tools/analysis/validate_mission_a6b2.py /tmp/mission-a6b1 /tmp/mission-a6b "$o/c0" \
  "$o/c1" "$o/plots" > "$o/runtime-summary.txt"
```

The A6b report's SIGTERM reproduction applies with `marker=hover_started` and the corrected configuration. The measured cleanup check also watched the run-specific `MC_A4A_DIR` staging marker in process environments and verified no matching processes after exit.

## Files and decision

Changed `src/webot_package/webot_package/webot_robot_driver.py`, `src/webot_package/test/test_multirotor_authority.py` and `src/webot_package/test/test_mission_runner.py`. Extended `tools/analysis/validate_mission_a6b1.py` to accept the native authority record following terminal status, and added `tools/analysis/validate_mission_a6b2.py`. Added this report, runtime summary and five SVGs. Recorded closure in the A6b acceptance plan and historical report, architecture ADR and execution guide.

**Outcome A closes A6b for the tested acceptance envelope. GO for MISSION-A6c.** No additional controller changes are required for closure. The translating threshold, retained-reference history and positive bias observed in some steady trajectories remain relevant limits when generalizing beyond the tested flights.
