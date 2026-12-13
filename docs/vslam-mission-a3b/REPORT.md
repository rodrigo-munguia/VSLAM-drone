# VSLAM-MISSION-A3b — Fixed-wing Webots mission execution

**PASS. GO for MISSION-A4a.** Five missions completed in Webots R2025a, including the 25 m/s circuit in the existing extended Earth world. Standalone replay matched all 55,953 model samples, commands, guidance decisions, and events exactly. The existing eastbound fixed-wing fixture passed its FW-A2a runtime checks. The changes are confined to the dedicated fixed-wing platform.

## Launch and reproduce

Run from the repository root with Webots on `PATH`. The launcher also accepts `--webots /absolute/path/to/webots`. The validation used the desktop Webots executable with a display available for both rendered and no-rendering runs.

```bash
export PYTHONPATH=src/webot_package
export PYTHONDONTWRITEBYTECODE=1
examples=docs/contracts/examples
docs=docs/vslam-mission-a3b
out=/tmp/mission-a3b-webots
mkdir -p "$out"
fw() { python3 -m webot_package.fixed_wing_webots "$@"; }

# Canonical rounded rectangle, with an 8 s viewport capture
fw --mission "$examples/earth-rectangle.mission.json" \
   --profile "$examples/fw-forward.profile.json" --mode fast \
   --images "$out/rectangle15" --capture-at 8 --log "$out/rectangle15.jsonl"

# Canonical racetrack, with straight and banked viewport captures
fw --mission "$examples/earth-racetrack.mission.json" \
   --profile "$examples/fw-forward.profile.json" --mode fast \
   --images "$out/racetrack15" --capture-at 4 --capture-at 20 --log "$out/racetrack15.jsonl"

# Same rectangle, alternative compatible environment and 20 m/s profile
fw --mission "$examples/earth-rectangle.mission.json" \
   --profile "$docs/fw-20.profile.json" --environment earth_aerial_probe_20.wbt \
   --mode fast --no-rendering --log "$out/rectangle20.jsonl"

# Explicit climb and descent, in the extended Earth environment
fw --mission "$docs/altitude.mission.json" \
   --profile "$examples/fw-forward.profile.json" --environment earth_aerial_a3d0_380_extended.wbt \
   --mode fast --images "$out/altitude" --capture-at 13 --capture-at 23 --log "$out/altitude.jsonl"

fw --mission "$docs/circuit-25.mission.json" \
   --profile "$docs/fw-25.profile.json" --environment earth_aerial_a3d0_380_extended.wbt \
   --mode fast --no-rendering --log "$out/circuit25.jsonl"

# Existing deterministic fixture mode
fw --fixture east --mode fast --no-rendering --log "$out/east.jsonl"

# Replay each sample, check acceptance, regenerate trajectory plots
python3 tools/analysis/validate_mission_a3b.py "$out" --plots "$out/plots"
```

Run a user-authored mission with `fw --mission ./survey.mission.json --profile ./survey.profile.json --environment earth_aerial.wbt --log "$out/survey.jsonl"`. Mission authors can copy the [V1 line example](altitude.mission.json) and [fixed-wing profile](../contracts/examples/fw-forward.profile.json), give each its own ID, set `earth-aerial` and `world_up` in the mission frame, and provide ENU geometry in metres. Join successive legs with matching endpoint positions and continuous horizontal tangents. Choose the cruise speed in the profile and check it against the geometry and aircraft envelope. The [V1 contract](../contracts/aerial-mission-v1.md) describes the fields. The optional `--aircraft-config ./aircraft.json` accepts an object of numeric [FW-A1 Config](../../src/webot_package/webot_package/fixed_wing_model.py) overrides. Environment, aircraft, mission, and profile are separate inputs. Without `--mission` and `--profile`, the original east fixture remains the default. `--config` continues to select fixture configuration.

Use rendering and repeat `--capture-at` with positive times on the 8 ms grid for viewport images. For cancellation evidence, use the racetrack command in realtime with `--log "$out/cancelled.jsonl"` and press Ctrl-C once flight has begun. The validator checks the cancellation record when that file is present.

## Preflight and execution boundary

The launcher copies both supplied JSON files into its private controller project. It strictly loads V1 mission and profile data, checks fixed-wing executor capabilities, compiles common geometry, and prepares the A3a guidance plan and feasibility checks before starting Webots. It then checks the audited world registration, world-up datum, 8 ms step, footprint and altitude floor, and builds the initial airborne state. Entry uses the compiled first position and ENU tangent, profile airspeed, local grade for the flight-path angle, and curvature for a feasible steady bank. FW-A1 constructs trim, and A3a validates guidance initialization. This slice starts on the nominal tangent in calm air.

Invalid JSON, stopped waypoints, a multirotor profile, unsupported entry or terminal policies, mismatched registration, unresolved home altitude, 25 m/s on the 65 m rectangle, and the 25 m/s circuit in the small site are rejected before simulator launch. Input errors return 2. Mission options require a mission/profile pair and are mutually exclusive with fixture selection.

The staged world contains the aircraft's initial pose at tick zero. At each interval, the dedicated controller consumes the previous guidance decision, advances FW-A1 once, applies the candidate pose, steps Webots synchronously, and verifies the read-back pose and clock. A3a then evaluates the new snapshot. JSONL records the mission and profile IDs and hashes, environment and hash, aircraft and guidance settings, initial state, model and Webots poses and time, consumed and next commands, reference and tangent, progress, segment and lap events, tracking errors, bank, airspeed, effective load, and stall margin. The final ledger entry carries the status, cause, and last valid committed state.

Completion stops at the directed final gate and returns 0. SIGINT or SIGTERM requests cancellation at a tick boundary and returns 130. The live SIGINT run retained tick 22 at 0.176 s, with 15 m/s airspeed and an exact match to the last logged committed state. Execution failures return 1. Model failure retains the preceding verified state, and guidance failure retains the state just verified at its boundary. The focused tests inject both failures and check that there is no extra step. If a simulator process exits before the controller can report a terminal record, the launcher records the process failure or operator cancellation. In that fallback the terminal state may be unavailable.

## Webots acceptance

| Mission | Final tick / time (s) | Lap times (s) | Segment entries | XTE RMS / max (m) | Altitude RMS / max (m) |
|---|---:|---|---:|---:|---:|
| Rectangle 15 m/s | 12,823 / 102.584 | 51.296, 102.584 | 15 | 0.634 / 1.454 | 0 / 0 |
| Racetrack 15 m/s | 12,290 / 98.320 | 49.160, 98.320 | 7 | 0.472 / 1.149 | 0 / 0 |
| Rectangle 20 m/s | 9,640 / 77.120 | 38.544, 77.120 | 15 | 2.032 / 3.899 | 0 / 0 |
| Climb and descent | 4,339 / 34.712 | Open route | 3 | 0 / 0 | 0.332 / 1.487 |
| Circuit 25 m/s | 16,856 / 134.848 | 67.424, 134.848 | 7 | 0.413 / 1.146 | 0 / 0 |

Every run issued exactly one completion event, with contiguous ticks from zero and the expected segment sequence and laps. The racetrack progressed across both line-to-arc and arc-to-line joins on each lap. All runs met the 3 m RMS and 8 m maximum cross-track limits. The climb/descent altitude RMS met the 0.5 m target. The 20 m/s rectangle increased cross-track RMS from 0.634 m to 2.032 m.

| Mission | Airspeed throughout (m/s) | Peak absolute bank (deg) | Minimum stall ratio | Peak effective load |
|---|---:|---:|---:|---:|
| Rectangle 15 | 15 | 22.373 | 1.803 | 1.081 |
| Racetrack 15 | 15 | 23.362 | 1.796 | 1.089 |
| Rectangle 20 | 20 | 34.924 | 2.264 | 1.220 |
| Climb and descent | 15 | 0 | 1.849 | 1.028 |
| Circuit 25 | 25 | 24.291 | 2.983 | 1.097 |

The aircraft remained above the default 1.2 stall margin with no model envelope flags. Independently reconstructed position error against Webots global position and applied fields was 0 m at logged precision. Peak orientation error was 6.94 × 10⁻¹⁶ rad and peak clock error was 2.74 × 10⁻¹¹ s. These pass the 10⁻⁵ m, 10⁻⁵ rad, and 10⁻⁸ s limits. Replaying FW-A1 and A3a directly from the logged configuration and verified input hashes reproduced the exact initial state, every state and command, committed/projected progress, tracking samples, events, and completion time. Tracking statistics therefore match sample for sample.

## Environment and clearance

The default and probe worlds each supply 500 × 500 m of centered ENU terrain, and the extended world supplies 1,000 × 1,000 m. The staging process reuses the existing terrain, orthophoto, structures, vegetation, and assets. Preflight screens the nominal route at intervals of at most 1 m and reserves 26.5 m horizontally (22 m guidance tracking threshold, 4 m illustrative airframe allowance, and 0.5 m sample allowance). Reference terrain datum is the world-up coordinate, with a 40 m supported reference floor. The inspected heightfields reach 16.303 m and the highest inspected scene primitive top is 22.073 m across the three worlds.

| Mission / site width | Nominal E × N bounds (m) | Observed E × N bounds (m) | Actual Z range (m) | Conservative vertical clearance (m) |
|---|---|---|---|---:|
| Rectangle 15 / 500 m | [−120, 120] × [−100, 100] | [−120.917, 120.926] × [−100.884, 100.884] | 60 | ≥33.927 |
| Racetrack 15 / 500 m | [−150, 150] × [−60, 60] | [−150.209, 150.209] × [−61.149, 61.149] | 60 | ≥33.927 |
| Rectangle 20 / 500 m | [−120, 120] × [−100, 100] | [−123.387, 123.387] × [−103.897, 103.899] | 60 | ≥33.927 |
| Climb and descent / 1,000 m | [−260, 260] × {−120} | [−260, 260.012] × {−120} | 59.971–70.524 | ≥33.898 |
| Circuit 25 / 1,000 m | [−330, 330] × [−160, 160] | [−329.908, 329.908] × [−161.144, 161.144] | 60 | ≥33.927 |

Clearance subtracts the highest inspected static top and 4 m from the minimum observed center altitude. All observed tracks fit their terrain with the airframe allowance. The climb fixture translates the standalone altitude profile into the extended site's coordinates and retains nominal 60–72 m geometry. The 25 m/s fixture uses 160 m turns and 340 m straights. The screen assumes the audited static assets and available terrain footprint. The illustrative aircraft has no collision model, and this slice provides neither terrain planning nor collision-clearance certification.

## Visual evidence

The SVGs compare the compiled reference in dashed orange with the actual Webots position read back in teal. The climb/descent chart uses east versus altitude with an expanded vertical scale. Live geometry overlays were deferred in favor of these offline plots.

- [Rectangle 15](plots/rectangle15.svg) and [rectangle 20](plots/rectangle20.svg)
- [Racetrack 15](plots/racetrack15.svg) and [circuit 25](plots/circuit25.svg)
- [Climb and descent elevation profile](plots/altitude.svg)

Actual Webots viewport captures illustrate aircraft attitude and the environment. The replay and pose logs provide numerical acceptance evidence.

| Straight flight, 4 s | Banked turn, 20 s |
|---|---|
| ![Straight racetrack flight](screenshots/racetrack15-mission-000500.jpg) | ![Banked racetrack turn](screenshots/racetrack15-mission-002500.jpg) |
| **Climb, 13 s** | **Descent, 23 s** |
| ![Climb](screenshots/altitude-mission-001625.jpg) | ![Descent](screenshots/altitude-mission-002875.jpg) |

The [rectangle at 8 s](screenshots/rectangle15-mission-001000.jpg) adds a second circuit view.

## Regressions and changed files

Passed all 19 MISSION-A1, 25 MISSION-A2, 13 MISSION-A3a, 12 FW-A1, and 8 focused A3b tests. The focused tests cover CLI/preflight rejection without simulator launch, tangent initialization, completion, cancellation, and model and guidance failures. The actual FW-A2a east fixture yielded 1,251 rows, zero position error, peak orientation error 2.22 × 10⁻¹⁶ rad, and peak clock error 2.15 × 10⁻¹³ s. Shared launch and multirotor code were outside the change, and a multirotor runtime was not rerun for this slice.

```bash
for pattern in test_mission_contract.py test_mission_geometry.py test_fixed_wing_guidance.py \
               test_fixed_wing_model.py test_fixed_wing_webots_mission.py; do
  python3 -m unittest discover -s src/webot_package/test -p "$pattern" || break
done
```

- Modified [fixed_wing_webots.py](../../src/webot_package/webot_package/fixed_wing_webots.py).
- Added [fixed_wing_mission.py](../../src/webot_package/webot_package/fixed_wing_mission.py), [test_fixed_wing_webots_mission.py](../../src/webot_package/test/test_fixed_wing_webots_mission.py), and [validate_mission_a3b.py](../../tools/analysis/validate_mission_a3b.py).
- Added this report, [altitude.mission.json](altitude.mission.json), [circuit-25.mission.json](circuit-25.mission.json), [fw-20.profile.json](fw-20.profile.json), [fw-25.profile.json](fw-25.profile.json), and the five SVG plots and five viewport captures linked above.

A3b supports nominal airborne entry and the three audited calm-air Earth worlds. Home-relative registration, arbitrary worlds, and live trajectory overlays remain outside this slice. The Webots marker texture resize warning occurred during staging; all verification thresholds passed. **GO for MISSION-A4a.** The fixed-wing mission path is validated through actual simulator execution.
