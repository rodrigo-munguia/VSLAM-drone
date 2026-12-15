# FW-A4b · Standalone SLAM payload kinematics

**Outcome A. GO for FW-A4c attachment and pose validation.** The standalone model supports rigid, ideal and finite-bandwidth stabilized mounting with one independently configurable camera–AHRS–laser assembly. On the historical 15 m/s disturbed straight, approximate stabilization reduced payload roll spread from 3.730° to 0.635° and 30 Hz camera relative-rotation p95 from 0.241° to 0.166°. The fixed-heading disturbed rectangle exercised both angular limits. The camera and laser extrinsics remained constant through every replay.

[Standalone user guide](GUIDE.md) · [Replay measurements and source digests](replay-summary.json) · [Mathematical contract](../contracts/slam-payload-v1.md) · [ADR](../adr/independent-slam-payload.md)

## Independent aircraft and payload AHRS

The future physical multirotor retains its rigid aircraft-mounted flight-control AHRS. A separate payload AHRS supplies orientation to LocalSLAM and inherits the full rigid or stabilized payload motion. Fixed wing supplies body attitude directly from its model. Its model attitude and the derived payload AHRS orientation are separate state quantities. This slice defines both frames and their relationship without instantiating devices.

The implementation is standard-library Python and consumes a timestamp and active body FLU-to-ENU pose. It has no aircraft type, weather, guidance, Webots, ROS or estimator dependencies. `initialize` and `step` produce immutable candidate state. `observe` retrieves pose and limit evidence without advancing time. The caller owns the aircraft pose and commit boundary. Nonfinite, nonunit or backward-time inputs fail explicitly. Configuration and replay retain distinct aircraft and payload identities.

## Geometry and mounting

`T_XY` maps coordinates from Y into X. The model evaluates `T_WM=T_WB T_BM`, `T_WP=T_WM T_MP` and `T_WS=T_WP T_PS` for each sensor. The active rotation quaternion order is XYZW. Positions are in metres, timestamps in seconds and angular parameters in radians. `T_MP=(Q,Qd)` rotates the offset `d` with the payload while preserving the aircraft-attached pivot. Rigid mode fixes `Q=I`, so the lever geometry follows the aircraft. Stabilized modes change `Q` and leave the pivot position attached to B.

In `slam-default`, P and the payload AHRS A coincide. The camera optical axes in P are right, aft and down, and its center is 0.10 m forward of A. This is the documented synthetic estimator lever used with the nominal optical basis, distinct from the articulated legacy Mavic device geometry. The laser emitter shares the camera center and its +X beam maps to camera +Z. The loader verifies this compatibility for `estimator_aligned` assemblies. `geometry_only` assemblies can define general fixed camera and laser poses. The output separately exposes whether that geometry fits the current range initializer's coaxial and co-located emitter assumption. No estimator calibration or update equation changes are needed for the model itself.

Ideal mode applies `Q*=R_WMᵀ R_WP*` exactly. Following-heading leveling uses aircraft body forward projected onto the ENU horizontal plane, independent of ground course. Fixed-heading targets an explicitly authored ENU heading. An undefined initial forward projection requires a configured fallback; a later degeneracy holds the last heading and sets a diagnostic. Ideal mode has unconstrained idealized angular motion.

Approximate mode clips the target rotation vector to a travel cone about the nominal mount, then applies the shortest geodesic error with gain `1−exp(−Δt/τ)`. It clips the resulting step to the configured relative rate times Δt. It starts at the feasible target, including travel clipping when needed. This choice avoids a synthetic startup transient and supersedes A4a's provisional nominal-start suggestion. The default response uses 0.20 s, 90°/s and a 35° travel cone. These are illustrative, uncalibrated settings. The mount origin is 0.50 m below B and the rotating payload origin is 0.08 m below the pivot in the nominal orientation. These offsets exercise lever geometry. Clearance, rendering and self-occlusion require Webots validation.

## Configuration and numerical validation

The package installs `slam-default`, with four independent mounts `slam-rigid`, `slam-ideal-stabilized`, `slam-stabilized` and `slam-stabilized-fixed-heading`. Named and custom JSON share strict V1 validation. The [custom mount](custom-payload.json) demonstrates sharing the default assembly with a different time constant and maximum relative rate. A built-package check loaded all four resources outside the source tree.

21 new test instances cover noncommuting transforms with analytically known lever positions, optical and beam geometry, independent AHRS pose, invariant sensor extrinsics, isolated and combined ideal leveling, heading seam and singular projection, constant-target exponential response, variable timestep refinement, simultaneous bounds, fixed-heading revolution, quaternion equivalence, orthogonality, proper determinant, deterministic replay and rejected-step isolation. Configuration checks cover packaged and relative custom sources, missing references, incompatible laser geometry, strict fields, duplicates, versions and invalid numbers.

## Historical aircraft replay

| Input | Existing evidence | Samples | Simulated duration (s) |
|---|---|---:|---:|
| Calm R65 rectangle | FW-A3b `calm-after.states` | 12,824 | 102.584 |
| Moderate 850 m straight | FW-A3d `e1.states`, 15 m/s, seed 42 | 7,484 | 59.864 |
| Moderate R65 rectangle | FW-A3c `rectangle.states`, 15 m/s, seed 42 | 13,841 | 110.720 |

Each replay uses the entire contiguous normalized pose span. The three main mounts receive identical B inputs. The last case also runs fixed heading. Source-file digests stay identical before and after replay. The preferred A7 calm straight and multirotor tangent-heading traces were unavailable as time-aligned full sequences in this workspace. The available calm rectangle and disturbed straight provide the calm and straight evidence. Aircraft-type independence is covered by the API boundary and mathematical fixtures. There were no new flights.

| Trajectory and mount | AHRS roll / pitch / circular heading spread (°) | Tilt RMS (°) | AHRS angular speed RMS (°/s) | Relative travel / rate maxima (° / °/s) | Travel / rate limit ticks |
|---|---|---:|---:|---|---|
| Calm rectangle, rigid | 8.915 / 0.043 / 103.057 | 13.970 | 10.238 | 0 / 0 | 0 / 0 |
| Calm rectangle, ideal | 0 / 0 / 103.057 | 0 | 9.270 | 22.609 / 8.139 | 0 / 0 |
| Calm rectangle, approximate | 0.845 / 0.005 / 103.080 | 0.846 | 9.297 | 22.561 / 8.054 | 0 / 0 |
| Moderate straight, rigid | 3.730 / 0.967 / 3.916 | 4.797 | 4.162 | 0 / 0 | 0 / 0 |
| Moderate straight, ideal | 0 / 0 / 3.916 | 0 | 2.447 | 10.377 / 8.305 | 0 / 0 |
| Moderate straight, approximate | 0.635 / 0.097 / 3.937 | 0.643 | 2.577 | 10.266 / 8.074 | 0 / 0 |
| Moderate rectangle, rigid | 10.460 / 0.910 / 91.221 | 14.465 | 11.231 | 0 / 0 | 0 / 0 |
| Moderate rectangle, ideal | 0 / 0 / 91.221 | 0 | 9.878 | 34.964 / 13.797 | 0 / 0 |
| Moderate rectangle, approximate | 1.022 / 0.093 / 91.213 | 1.027 | 9.933 | 34.877 / 13.446 | 0 / 0 |
| Moderate rectangle, fixed heading | 6.060 / 2.661 / 95.899 | 8.675 | 22.465 | 35.000 / 90.000 | 11,813 / 576 |

Tilt measures payload up versus world up. Full orientation-target RMS includes heading error. For the approximate following-heading straight and rectangle those errors were 0.643° and 1.028°. Fixed heading reached 96.333° orientation-target RMS because the turning aircraft carried the mount beyond its feasible target. Travel activity counts clipped **targets**, while the actual mount remains inside the travel bound. At the opposite-heading seam the shortest feasible target can switch sides. Approximate rotation still obeys the relative rate bound, which is why this saturated fixed-heading example can increase world angular speed. The fixed-heading mode is useful as a diagnostic control; the default for FW-A4c is aircraft-following heading.

The moderate straight's 8 ms lever-arm increment p95 was 0.530 mm at A and 0.513 mm at C with rigid mounting, versus 0.460 mm at A and 0.448 mm at C with approximate mounting. These increments measure the change in each origin's offset from aircraft position between samples. Absolute origin translation includes carrier travel. Across all replays the maximum recovered internal translation error was 3.59 × 10⁻¹³ m and internal rotation error 6.67 × 10⁻¹⁶ rad, from inverse/compose floating-point arithmetic.

## Observation-interval motion

Entries are p95 translation in metres and relative rotation in degrees. The same rotation magnitude appears at A and C because their relative orientation is a constant rotation; their world axes and origin translations differ. The A7 sampler uses time-aligned interpolation within continuous spans. The JSON evidence contains RMS, p95, maxima and pair counts for B, A and C at all rates and for every mode.

| Trajectory and reference | 15 Hz m / ° | 30 Hz m / ° | 60 Hz m / ° |
|---|---|---|---|
| Calm rectangle, B | 1.0000 / 1.0107 | 0.5000 / 0.5054 | 0.2500 / 0.2527 |
| Calm rectangle, approximate A | 1.0033 / 1.0094 | 0.5016 / 0.5045 | 0.2508 / 0.2522 |
| Calm rectangle, approximate C | 1.0033 / 1.0094 | 0.5016 / 0.5045 | 0.2508 / 0.2522 |
| Moderate straight, B | 1.0057 / 0.4801 | 0.5027 / 0.2410 | 0.2514 / 0.1202 |
| Moderate straight, rigid A and C | 1.0060 / 0.4801 | 0.5029 / 0.2410 | 0.2515 / 0.1202 |
| Moderate straight, ideal A and C | 1.0059 / 0.3269 | 0.5029 / 0.1631 | 0.2515 / 0.0812 |
| Moderate straight, approximate A | 1.0059 / 0.3333 | 0.5029 / 0.1661 | 0.2515 / 0.0830 |
| Moderate straight, approximate C | 1.0060 / 0.3333 | 0.5029 / 0.1661 | 0.2515 / 0.0830 |
| Moderate rectangle, B | 1.2672 / 1.4341 | 0.6335 / 0.7173 | 0.3168 / 0.3586 |
| Moderate rectangle, approximate A and C | 1.2674 / 1.3979 | 0.6339 / 0.6977 | 0.3170 / 0.3490 |
| Moderate rectangle, fixed-heading A and C | 1.2674 / 3.6433 | 0.6339 / 1.7177 | 0.3170 / 0.8806 |

Turns retain yaw motion in following-heading mode, explaining the smaller change in rectangle rotation p95 than on the disturbed straight. These are derived optical and AHRS poses, with no rendered images or generated observations. [Calm rectangle diagnostic](calm-rectangle.svg) · [Disturbed straight diagnostic](moderate-straight.svg)

## Reproduce

Run from the repository root with the existing normalized files from A3b, A3c and A3d. Use fresh output filenames. The individual reports document the native-to-common export path if the named states need to be regenerated from archived native logs.

```bash
export PYTHONPATH="src/webot_package:${PYTHONPATH:-}" PYTHONDONTWRITEBYTECODE=1
out=$(mktemp -d)
replay() { python3 tools/analysis/replay_slam_payload.py "$@"; }
replay --states /tmp/fw-a3b/calm-after.states \
  --label 'Historical calm R65 rectangle · offline payload replay' \
  --output "$out/calm-rectangle.json" --plot "$out/calm-rectangle.svg"
replay --states /tmp/fw-a3d-live/e1.states \
  --label 'Historical 15 m/s moderate straight · offline payload replay' \
  --output "$out/moderate-straight.json" --plot "$out/moderate-straight.svg"
replay --states /tmp/fw-a3c/rectangle.states \
  --label 'Historical 15 m/s moderate R65 rectangle · offline payload replay' \
  --payload slam-rigid --payload slam-ideal-stabilized \
  --payload slam-stabilized --payload slam-stabilized-fixed-heading \
  --output "$out/moderate-rectangle.json"
python3 - "$out" <<'PY'
import json
from pathlib import Path
import sys

out = Path(sys.argv[1])
names = ("calm-rectangle", "moderate-rectangle", "moderate-straight")
combined = {n: json.loads((out / f"{n}.json").read_text()) for n in names}
(out / "replay-summary.json").write_text(json.dumps(combined, indent=2, allow_nan=False) + "\n")
PY
```

## Regression, files and FW-A4c boundary

99 tests passed from `src/webot_package/test/`. The suites were `test_slam_payload.py`, `test_fixed_wing_model.py`, `test_fixed_wing_guidance.py`, `test_fixed_wing_webots_mission.py`, `test_fixed_wing_wind.py`, `test_fixed_wing_disturbance.py`, `test_mission_results.py`, `test_mission_motion.py` and `test_mission_runner.py`. The pre-slice production hash inventory of `src/`, `config/` and `launch/` differs only in `src/webot_package/setup.py` for packaged resources. Existing aircraft execution modules, named atmospheric profiles and estimators retain their bytes.

- Added `src/webot_package/webot_package/slam_payload.py` and `slam_payload_config.py`, with `payload_resources/assemblies/slam-default.json` and `payload_resources/mounts/{slam-rigid,slam-ideal-stabilized,slam-stabilized,slam-stabilized-fixed-heading}.json` in the same package.
- Added `src/webot_package/test/test_slam_payload.py` and `tools/analysis/replay_slam_payload.py`. Updated `src/webot_package/setup.py` to include the JSON files in the Python package.
- Updated `docs/adr/independent-slam-payload.md` and `docs/contracts/slam-payload-v1.md`. Added this report, `GUIDE.md`, `custom-payload.json`, `replay-summary.json`, `calm-rectangle.svg` and `moderate-straight.svg` in this directory.

For FW-A4c, compute and validate the aircraft candidate, evaluate the payload candidate at that same time, and queue the aircraft pose and one adjustable assembly pose. Advance Webots once. Verify actual aircraft and payload read-back against both candidates before committing the two state records and publishing pose evidence. Keep one step owner and fixed A/C/L child transforms. Sensor acquisition, ROS binding, lever correction for auxiliary aids, and estimator validation remain follow-up work. **GO for FW-A4c** using the historical 15 m/s moderate baseline and the documented limits.
