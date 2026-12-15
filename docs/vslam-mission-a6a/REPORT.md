# VSLAM-MISSION-A6a — Unified launcher and platform selection

**Outcome A. GO for MISSION-A6b.** The unified launcher ran fixed-heading and tangent-heading multirotor, native unified-reference multirotor, and fixed wing. All four complete JSONL traces were byte-identical to fresh direct-launch runs. The fixed-wing alternative Earth world also completed, and both aircraft cancelled through the common entry point with exit 130 and no surviving simulator processes.

## Launcher and configuration

The [execution guide](../guides/unified-mission-execution.md) contains executable commands for all aircraft and heading choices, environment selection, dry-run, rendering, logs, and an unsupported stationary action. The common entry point is `python3 -m webot_package.mission_runner`. The V1 profile is authoritative for platform. An optional `--platform` checks consistency. Executor selection defaults to fixed wing for fixed-wing profiles and velocity for multirotor profiles. `--executor unified` selects the native unified reference path. Both multirotor executors use the existing V1 `continuous_holonomic` guidance selector, so executor selection stays in the launcher.

Four version-1 JSON files live in [mission_configurations](../../src/webot_package/resource/mission_configurations).

| Name | Scope | Resolved behavior |
|---|---|---|
| `mc-conservative` | Multirotor velocity | Native defaults, including 12° / 2.5 m/s² and 0.85 m/s² slew |
| `mc-continuous` | Multirotor velocity | 25° / 4.5 m/s², 1.30 m/s² slew, experimental target ≤5 m/s, authored 7 m/s internal velocity ceiling, tangent feedforward only when declared |
| `mc-unified` | Multirotor unified | Native fixed-heading defaults, separate from the A4e/A5 velocity envelope |
| `fw-default` | Fixed wing | Existing FW-A1 model defaults, with the dedicated numeric aircraft override path available |

Default configuration is selected for the executor unless a name is supplied. An explicit name must match its platform and executor; its version, identifier, values and authorization flags are checked. The named continuous configuration rejects a profile that declares any maximum other than 7 m/s. It leaves all authored profile fields in place. Optional fixed-wing `--aircraft-config` uses the native override parser and model validation. Runtime options only affect staging, pacing, rendering and output. The common interface exposes no arbitrary multirotor tuning overrides.

## Preflight, environments and process ownership

The runner calls each existing launcher's `main(argv, …)` in the same process. Small preflight callbacks expose the already-validated native inputs and compiled path. The original platform-specific capability checks, geometry compilation, environment checks, aircraft feasibility and world staging remain the execution gates. Dry-run stops at that boundary, prints the resolved manifest as JSON, starts no Webots process and does not create user output paths. It validates configuration, path/frame registration and output destinations. Runtime assets and physical behavior are deferred. Preflight does not certify collision clearance.

The multirotor adapter now accepts an explicit environment selection that resolves to its existing Earth scene. It rejects alternatives. Fixed-wing continues to accept its three audited Earth worlds including the probe and extended variants. Names or absolute paths must resolve to the supported world itself. No world assets or registrations changed.

Normal runs snapshot mission and profile inputs in the existing private controller projects and compare their hashes with the orchestration selection. The separate `<log>.manifest.json` records authored inputs, configuration source and version, the effective dedicated invocation, resolved controller or aircraft settings, compiled path IDs and length, lap counts, environment, runtime options and terminal exit status. Native logs remain unchanged. The runner does not launch a second controller, supervise Webots, or handle tick-level commands. Existing dedicated signal handlers receive operator signals directly.

## Runtime evidence and parity

Fresh dedicated baselines were used because the earlier raw logs were unavailable in this session. All used the same current source, Earth world, effective settings and fast pacing. Full-file `cmp` matched each direct and common log, including native metadata, state and command records, events and terminal rows.

| Mission and executor | Unified elapsed simulation time | Native records | Laps | Tracking evidence |
|---|---:|---:|---:|---|
| Common rectangle, fixed-heading velocity | 398.128 s | 49,768 | 2 | XTE RMS 0.05795 m, altitude RMS 0.43138 m |
| Common rectangle, tangent-heading velocity | 398.176 s | 49,774 | 2 | XTE RMS 0.02306 m, altitude RMS 0.43133 m |
| Common rectangle, fixed wing at 15 m/s | 102.584 s | 12,826 | 2 | 12,824 model/pose ticks, recorded position parity error 0 m |
| Eastbound straight, unified reference at 3 m/s | 97.888 s | 12,238 | Open | XTE RMS 0.00408 m, altitude RMS 0.08797 m |

All returned 0. The tangent configuration selected geometric yaw-rate feedforward and matched the direct invocation that explicitly enabled it. Fixed-wing launch in `earth_aerial_probe_20.wbt` completed at 102.584 s. Only the environment path and hash changed in its metadata. All remaining bytes were identical to the default world run. Direct versus common comparisons retain exact initial values, effective native configuration, command and aircraft state sequence, segment and lap progression, and completion. The common rectangle geometry resolved to 1,536.8140899333466 m for both platforms.

A live SIGTERM to the common multirotor launch in tracking reached terminal hold at 50.024 s, with final horizontal speed 0.0512 m/s. The common fixed-wing launch accepted SIGTERM and retained last committed tick 67 at 0.536 s with 15 m/s airspeed. Both manifests recorded `cancelled` and exit 130. Process inspection observed four multirotor and three fixed-wing test child processes with their private staged-project identifiers. No processes with either identifier survived launcher exit.

### Reproduce direct comparisons

Run the following after sourcing the workspace as in the guide. The `fixed.jsonl` and `tangent.jsonl` common runs come from the guide.

```bash
o=/tmp/mission-a6a
e=docs/contracts/examples
q="$e/earth-rectangle.mission.json"
a=docs/vslam-mission-a4a
fw="$e/fw-forward.profile.json"
tangent=docs/vslam-mission-a5/tangent-5.profile.json
fixed=docs/vslam-mission-a4d/h3.profile.json
settings=(--experimental-speed --experimental-headroom --max-tilt-deg 25 \
  --max-horizontal-accel 4.5 --max-reference-slew-mps2 1.30)
python3 -m webot_package.multirotor_webots --mission "$q" --profile "$fixed" \
  "${settings[@]}" --mode fast --log "$o/fixed-direct.jsonl"
python3 -m webot_package.multirotor_webots --mission "$q" --profile "$tangent" \
  "${settings[@]}" --tangent-yaw-feedforward --mode fast --log "$o/tangent-direct.jsonl"
python3 -m webot_package.fixed_wing_webots --mission "$q" --profile "$fw" \
  --mode fast --no-rendering --log "$o/fw-direct.jsonl"
python3 -m webot_package.mission_runner --mission "$q" --profile "$fw" \
  --mode fast --no-rendering --log "$o/fw-runner.jsonl"
python3 -m webot_package.multirotor_webots --executor unified \
  --mission "$a/east.mission.json" --profile "$a/mc-3.profile.json" --mode fast --log "$o/unified-direct.jsonl"
cmp "$o/fixed-direct.jsonl" "$o/fixed.jsonl"
cmp "$o/tangent-direct.jsonl" "$o/tangent.jsonl"
cmp "$o/fw-direct.jsonl" "$o/fw-runner.jsonl"
cmp "$o/unified-direct.jsonl" "$o/unified.jsonl"
```

For cancellation, start the guide's multirotor straight or fixed-wing rectangle through the runner, preferably in realtime. Send SIGINT or SIGTERM after tracking starts, and check the JSONL terminal and manifest exit status.

## Negative tests and regressions

**195 selected tests passed**, including all 186 A5 tests and nine focused runner tests. Negative coverage includes invalid platform/executor/configuration, profile and executor conflicts, invalid configuration values, unsupported tangent heading for unified, unsupported stationary actions, invalid speed semantics, unresolved altitude, registration mismatch, unsupported environment, infeasible fixed-wing speed, missing inputs, invalid outputs and invalid extra tuning flags. Dry-run tests use actual native preflight and assert that no Popen occurs and the requested output directory is absent. Exit-status tests verify the resolved manifest for success, failure and cancellation. Actual signal propagation was tested in both native branches.

Dedicated launch commands, `launch2.sh`, legacy `pointa` and ROS driver code are preserved. No unrelated ROS waypoint campaign was rerun. A6a does not add mixed actions, results normalization, arbitrary environments or a new controller.

## Changed files

- Added [mission runner](../../src/webot_package/webot_package/mission_runner.py), [runner tests](../../src/webot_package/test/test_mission_runner.py) and the four [named configuration files](../../src/webot_package/resource/mission_configurations).
- Updated the [fixed-wing launcher](../../src/webot_package/webot_package/fixed_wing_webots.py) and [multirotor launcher](../../src/webot_package/webot_package/multirotor_webots.py) with the callable preflight hook. The multirotor environment selector retains its existing audited world.
- Added this report and [execution guide](../guides/unified-mission-execution.md), and updated the [architecture ADR](../adr/unified-aerial-mission-architecture.md).

**Outcome A. GO for MISSION-A6b.** The orchestration boundary preserves the validated native behavior. Mixed-action mission execution and common result/lifecycle harmonization remain separate slices.
