# VSLAM-MISSION-A6c · Common lifecycle and experiment results

**Outcome A. GO for MISSION-A7.** The offline V1 adapter normalized all five supported execution modes, preserved their state and speed semantics, and reproduced the corrected historical cross-track and altitude metrics at the same measurement windows. A new inclined fixed-wing flight demonstrated the distinction between air-total and ground-horizontal speed. A fresh corrected mixed mission produced an identical native trace to its A6b.2 baseline. The native controllers, telemetry writers, launchers and manifests were outside the implementation changes.

[Versioned result contract](../contracts/aerial-experiment-result-v1.md) · [Offline guide](../guides/aerial-experiment-results.md) · [Native field inventory and source mapping](NATIVE-MAPPING.md) · [Runtime validation ledger](runtime-validation.txt)

## Implementation and semantics

`mission_results` reads native JSONL with bounded in-memory state. It selects the adapter from the metadata and, where needed, native record structure. Each adapter preserves the native clock and declares its state provenance. The common layer normalizes lifecycle observations, emits discrete evidence without creating mission decisions, and produces summary metrics and time-indexed exports. Existing launch workflows remain the producers of native log and manifest. The standalone normalizer can be run on a finished, failed, cancelled or partially available trace.

| Mode | Actual state | Reference and progression | Speed |
|---|---|---|---|
| Velocity, fixed or tangent | Pre-command GPS ENU state and native IMU RPY. Quaternion reconstructed as active FLU-to-ENU. | Spatial lookahead and actual bounded projection; committed progress is separate. | Ground-horizontal target and actual speed, separate from the horizontal command. |
| Velocity, mixed | Same physical state source. | Adds block-local and cumulative committed progress, authored stationary target and explicit block/action events. | Authored cruise target and stop-aware active speed stay separate. |
| Unified reference | Same physical state source and tick semantics. | Time-dependent commanded position, velocity and acceleration. Scheduled, projected and committed path distances remain distinct. | Ground-horizontal target, with scheduled velocity carried separately. |
| Fixed wing | Committed Webots position and rotation matrix. Velocity and airspeed come from the time-aligned kinematic model. | Projected geometric reference, native cursor, committed/projected progress and laps. The active acquired cursor maps to moving tracking. | Air-total target and model airspeed separately from both ground speeds. |

The exporter carries source paths and hashes, manifest configuration and invocation when supplied, named environment and frame, and native input provenance. It compiles authored geometry only from hash-verified mission bytes. It represents unknown values as null and reports missing manifest provenance for dedicated historical logs. Phase intervals come from adjacent observed samples or explicitly documented cursor inference. The result preserves actual stationary holds, valid hover intervals, heading preparation, and partial actions. It does not infer estimator readiness from mission time or apply the 10 s LocalSLAM preparation policy.

Travelled distance sums observed position chords and skips temporal gaps. Ground speed provides sample mean and a separate trapezoidal time mean. Tracking errors are sample-weighted over declared `moving_tracking` samples, with explicit time bounds when requested. Exact nearest-rank absolute p95 for altitude and cross-track uses a bounded binary spool, so historical diagnostics do not have to be loaded into memory. Velocity-heading alignment uses ground speed at or above 2 m/s. Original timestamps remain visible, and normalized elapsed time is relative to the first retained state rather than an assumed engine start.

## Flight-log validation and reconciliation

The fixed-heading and tangent-heading rectangle figures use the complete tracking interval, including ordinary moving joins. The R30 calculation uses the original A5-style settled window, 45.072–102.200 s in this corrected trace. The out-and-back return windows are 67.512–70.816 s fixed and 76.096–79.256 s tangent, as recorded in A6b.2. Observed duration below is last retained state minus first retained state.

| Native flight | Common evidence |
|---|---|
| Corrected fixed-heading rectangle | 49,764 states, 398.104 s observed, two laps. XTE RMS **0.057947 m**, altitude RMS **0.453401 m**. |
| Corrected tangent-heading rectangle | 49,770 states, 398.152 s observed, two laps. XTE RMS **0.023051 m**, altitude RMS **0.453408 m**. |
| Corrected tangent R30 | Two laps, settled XTE RMS **0.047928 m**, heading error RMS **2.844°**, and velocity alignment RMS **2.804°**. |
| Corrected fixed and tangent returns | Altitude RMS **0.011057 m** and **0.009638 m** respectively. Largest checked settled arrival XY error **0.235927 m** on the fixed out-and-back. |
| Corrected mixed resume | 13,032 states, two moving blocks, stop then hover, 5.000 s valid hover, then tangent heading preparation and resumption. |
| Corrected multiple actions | Independent valid hovers of 5.000 and 3.000 s, with two native interruptions before the first hover qualified. |
| Unified eastbound | 12,236 states, 97.880 s observed, fixed heading; scheduled and physical progress remain independently accessible. Whole-tracking XTE RMS **0.004077 m**. |
| A6a fixed-wing rectangle | 12,824 committed poses, 102.584 s from airborne tick zero, two laps at a 15 m/s air-total request. Whole-tracking XTE RMS **0.634023 m**. |
| Fresh inclined fixed wing | 4,340 committed poses, completed at 34.712 s. At 24.584 s the model airspeed was **15.000 m/s**, ground-horizontal speed **14.957 m/s** and vertical speed **−1.135 m/s**. |
| Hover cancellation | Exit 130 and `cancelled`. Last observed valid time for the active `inspect` hover was about 3.648 s. No hover completion or resumed block was inferred. |
| Fixed-wing cancellation | Exit 130 and `cancelled`, with 68 airborne committed poses retained. |
| Native stale-source failure | `runtime_failure` with the native stale-boundary reason and 4,146 normal and fault-braking states. The dedicated log has no process manifest, so process exit status is unavailable in the normalized summary. |

The reconciled multirotor values agree with the original A6b.2 metrics at their published precision. The common whole-tracking mixed altitude RMS of 0.314 m combines moving blocks. Its return-only historical RMS is 0.083 m. The two values apply different documented windows. The fixed-wing common error uses committed pose and projected geometry, rather than any separately enforced fixed-heading target. Whole-flight travelled distance includes observed acquisition and terminal motion. On the same rectangle the common output measured **1,666.969 m** horizontal travel for the fixed-heading multirotor and **1,538.760 m** for fixed wing. These are trajectories under different execution policies and durations.

Terminal outcomes resolve native evidence together with reported launcher status. Malformed or missing terminal evidence stays incomplete, contradictions become unknown and failed runs keep valid trajectory prefixes. The deterministic cases exercise truncated JSON, nonfinite samples, gaps, duplicate completion events, hash mismatches and terminal disagreement. All **216 tests passed**, comprising the 204 A6b.2 regressions and 12 new result tests. Repeating the same native mixed log and manifest yielded byte-identical summary, state, event and interval files. A post-run digest of every validation log matched the bytes hashed by the reader. The fresh inclined run used the existing extended Earth environment documented in A3b. The fresh mixed trace matched the full corrected A6b.2 native JSONL, including the optional altitude diagnostics.

## Offline examples and reproduction

[Same geographical mission comparison](plots/same-mission.svg) · [Mixed lifecycle and inclined speed semantics](plots/mixed-and-inclined.svg) · [Mixed events](examples/mixed-events.jsonl) · [Mixed intervals](examples/mixed-intervals.jsonl) · [Inclined state](examples/inclined-state.jsonl) · [Inclined summary](examples/inclined-summary.json)

From the repository root, use the staged historical logs if available and write results to a fresh directory. The normalizer needs only the source package and standard-library Python.

```bash
export PYTHONPATH="src/webot_package:$PYTHONPATH"
o=$(mktemp -d)
mc=/tmp/mission-a6b2/c1
a=/tmp/mission-a6a
mission=docs/contracts/examples/earth-rectangle.mission.json
result() { python3 -m webot_package.mission_results "$@"; }

result --log "$mc/rectangle-fixed.jsonl" --mission "$mission" --summary "$o/mc.json" \
  --states "$o/mc.states" --intervals "$o/mc.intervals"
result --log "$mc/rectangle-tangent.jsonl" --mission "$mission" --summary "$o/tangent.json"
result --log "$mc/orbit.jsonl" --mission docs/vslam-mission-a4e/right30-two-laps.mission.json \
  --window 45.072 102.200 --summary "$o/r30.json"
result --log "$mc/fixed.jsonl" --manifest "$mc/fixed.jsonl.manifest.json" \
  --window 67.512 70.816 --summary "$o/return-fixed.json"
result --log "$mc/tangent.jsonl" --manifest "$mc/tangent.jsonl.manifest.json" \
  --window 76.096 79.256 --summary "$o/return-tangent.json"
result --log "$mc/mixed-control.jsonl" --manifest "$mc/mixed-control.jsonl.manifest.json" \
  --summary "$o/mixed.json" --events "$o/mixed.events" --states "$o/mixed.states" \
  --intervals "$o/mixed.intervals"
result --log "$mc/multi.jsonl" --manifest "$mc/multi.jsonl.manifest.json" --events "$o/multi.events"
result --log "$a/unified-runner.jsonl" --manifest "$a/unified-runner.jsonl.manifest.json" --summary "$o/unified.json"
result --log "$a/fw-runner.jsonl" --manifest "$a/fw-runner.jsonl.manifest.json" --summary "$o/fw.json" \
  --states "$o/fw.states" --intervals "$o/fw.intervals"
result --log "$mc/cancel-hover.jsonl" --manifest "$mc/cancel-hover.jsonl.manifest.json" --summary "$o/cancelled.json"
result --log "$a/fw-cancel.jsonl" --manifest "$a/fw-cancel.jsonl.manifest.json" --summary "$o/fw-cancel.json"
result --log "$mc/stale.jsonl" --mission docs/vslam-mission-a6b/mixed-resume.mission.json --summary "$o/stale.json"
```

For the two fresh flights, source ROS Jazzy and the workspace overlay before using the existing launcher with Webots on `PATH`.

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
python3 -m webot_package.mission_runner --mission docs/vslam-mission-a3b/altitude.mission.json \
  --profile docs/contracts/examples/fw-forward.profile.json --environment earth_aerial_a3d0_380_extended.wbt \
  --mode fast --no-rendering --log "$o/inclined.log"
python3 -m webot_package.mission_runner --mission docs/vslam-mission-a6b/mixed-resume.mission.json \
  --profile docs/vslam-mission-a5/tangent-5.profile.json --configuration mc-continuous --mode fast \
  --altitude-diagnostics --log "$o/fresh-mixed.log"
result --log "$o/inclined.log" --manifest "$o/inclined.log.manifest.json" \
  --summary "$o/inclined.json" --states "$o/inclined.states"
result --log "$o/fresh-mixed.log" --manifest "$o/fresh-mixed.log.manifest.json" --summary "$o/fresh-mixed.json"
cmp "$o/fresh-mixed.log" "$mc/mixed-control.jsonl"

python3 tools/analysis/plot_mission_results.py --multirotor "$o/mc.states" --multirotor-intervals "$o/mc.intervals" \
  --fixed-wing "$o/fw.states" --fixed-wing-intervals "$o/fw.intervals" --inclined "$o/inclined.states" \
  --mixed "$o/mixed.states" --mixed-intervals "$o/mixed.intervals" --output "$o/plots"
```

## Architecture and limits

Added `mission_results.py` and `mission_result_adapters.py` in `src/webot_package/webot_package`, focused tests in `src/webot_package/test/test_mission_results.py`, and the common-export demonstration in `tools/analysis/plot_mission_results.py`. Added the contract, offline guide and this report directory, and recorded the offline result-layer decision in the unified aerial mission ADR.

The supported scope is native aerial **mission** telemetry. Legacy ROS waypoint logs and unrelated fixed-wing fixture telemetry have different record families. Missing authored inputs prevent verified geometry reconstruction, older logs omit some alignment and configuration provenance, and multirotor airspeed, payload pose and estimator readiness remain unavailable. The validated subset supplies the essential observation interface for A7. [Architecture decision](../adr/unified-aerial-mission-architecture.md)
