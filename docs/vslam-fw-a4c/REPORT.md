# FW-A4c · Webots payload attachment and pose validation

**Outcome A. GO for FW-A5a.** All five Webots missions completed. Rigid, ideal and approximate mounts used the same attached scene hierarchy and matched independent standalone replay at the same simulator tick. Payload choice preserved the complete aircraft record, including guidance commands and atmospheric response. On the moderate straight, approximate stabilization reduced actual payload roll spread from 3.730° to 0.635° and optical-reference 30 Hz relative-rotation p95 from 0.241° to 0.166°.

[Predeclared acceptance](ACCEPTANCE.md) · [Machine-readable measurements](pose-validation.json) · [Actual reference-motion plots](payload-motion.svg) · [Execution guide](../guides/unified-mission-execution.md#fixed-wing-slam-payload-attachment)

## Architecture and execution boundary

The dedicated launcher and unified mission runner accept `--payload NAME_OR_JSON` independently of aircraft, mission, profile, environment and disturbances. The existing no-payload path stages the original aircraft PROTO as before. When enabled, the staging adapter replaces the existing empty attachment marker with one reusable nonphysical reference subtree in the private PROTO. There is no second Robot, collision shape, added mass or physics joint. The adjustable mount rotation is exposed as one PROTO field.

```text
B  FixedWingKinematic Robot
└─ M  PAYLOAD_MOUNT                     configured T_BM
   └─ SLAM_ADJUSTABLE                   rotation Q, zero translation
      └─ P  SLAM_PAYLOAD                translation d
         ├─ A  SLAM_AHRS               fixed T_PA
         ├─ C  SLAM_CAMERA_OPTICAL     fixed T_PC
         └─ L  SLAM_LASER              fixed T_PL
```

Here `T_XY` maps Y coordinates into X. Webots applies Q once to the child translation d, realizing `T_MP=(Q,Qd)`. The renderer's references use the existing camera optical and laser frame conventions. A canonical active XYZW mount quaternion is converted to normalized axis plus `2 atan2(norm(q_xyz),q_w)`, while global read-back uses the existing verified active row-major matrix converter. The laser beam is actual L +X expressed in ENU. For the default geometry it coincides with C +Z. The AHRS frame A is the payload reference P. Fixed-wing aircraft attitude comes from the aircraft model. The physical multirotor keeps its body-mounted flight-control AHRS and will need a separate payload device in a later slice.

Preflight resolves and validates the two configuration inputs. It records exact source locations and SHA-256 digests, resolved transforms, mount mode, heading policy, limits and range-initializer compatibility in native metadata and the unified manifest. Both source byte streams are copied into the private project. The controller reopens those staged bytes without resolving the authored assembly reference again. The initial rotation is authored in the private world so tick zero already matches the A4b initialization policy. Named mounts, the custom example and fixed-heading selection were inspected with dry-run. A multirotor payload request fails preflight. The common results adapter verifies both source digests and keeps its aircraft-origin state export.

For each step, the existing aircraft controller validates its flight candidate, evaluates the A4b payload candidate from that same pose and timestamp, then queues Q and the aircraft pose. It calls Webots once, reads B and all five payload reference nodes, checks clock, scene pose, relative transform, fixed sensor geometry and beam, then advances the last verified state. Candidate failures before stepping preserve both states and simulation time. A post-step read-back mismatch produces a runtime failure while retaining the last verified records. The simulator may already have stepped. Cancellation and success retain existing terminal semantics. Native `payload.actual` contains genuine Supervisor world read-back, separate from `expected_payload`, the commanded mount rotation, and numerical residuals.

## Campaign and exact aircraft parity

| Case | Route and payload | Duration | Verified payload ticks | Evidence |
|---|---|---:|---:|---|
| E0 | Calm R65 rectangle, disabled | 102.584 s | — | Complete, native bytes identical to archived FW-A3b calm trace |
| E1 | Calm R65 rectangle, rigid | 102.584 s | 12,824 | Complete, all 12,826 aircraft records match E0 |
| E2 | Calm R65 rectangle, ideal following heading | 102.584 s | 12,824 | Complete, all 12,826 aircraft records match E0 |
| E3 | Moderate 850 m straight, rigid | 59.864 s | 7,484 | Complete, all 7,486 aircraft records match archived FW-A3d E1 |
| E4 | Moderate 850 m straight, approximate following heading | 59.864 s | 7,484 | Complete, all 7,486 aircraft records match E3 |

The rectangle used the audited Earth world; the straight used the existing extended Earth registration. Both used `fw-default`, 15 m/s and an 8 ms step. E3 and E4 used `fw-disturbance-moderate`, seed 42 and the existing default disturbance response. Aircraft parity compares every parsed native record with only the new `payload` field removed, including the metadata, full states, airspeed, ground velocity, forcing, response, guidance and terminal status. E0 also passed raw byte comparison. SLAM and sensor generation were absent throughout.

## Actual Webots pose checks

The independent verifier starts with the actual committed B matrix, position and Webots time, initializes a fresh A4b state from resolved metadata and replays each tick without a time correction. It compares actual M/P/A/C/L against the resulting candidates. The gate used 10⁻⁵ m and rad, 10⁻⁸ s and 10⁻⁵ laser unit-vector distance. There were zero missing or invalid committed samples and zero timestamp mismatches in all four enabled cases. Values below are per-run maxima across the five references. Case-level and per-frame RMS/max values are available in the JSON.

| Case | Max world position residual (m) | Max world rotation residual (rad) | Same-tick P RMS position / rotation (m / rad) | ±1 tick P RMS position / rotation (m / rad) |
|---|---:|---:|---|---|
| E1 | 1.59 × 10⁻¹⁴ | 1.19 × 10⁻¹⁴ | 1.08 × 10⁻¹⁵ / 9.31 × 10⁻¹⁶ | 0.120 / 0.00143 |
| E2 | 1.35 × 10⁻⁹ | 1.35 × 10⁻⁸ | 8.73 × 10⁻¹⁶ / 1.77 × 10⁻¹⁰ | 0.120 / 0.00129 |
| E3 | 5.69 × 10⁻¹⁴ | 2.13 × 10⁻¹⁵ | 1.18 × 10⁻¹⁵ / 3.39 × 10⁻¹⁶ | 0.114 / 0.000581 |
| E4 | 5.69 × 10⁻¹⁴ | 8.60 × 10⁻¹⁵ | 2.22 × 10⁻¹⁵ / 2.72 × 10⁻¹⁵ | 0.114 / 0.000360 |

Across the campaign, the worst pivot attachment position residual was 3.19 × 10⁻¹³ m. The worst internal relative position residual was 3.25 × 10⁻¹³ m and rotation residual below 4 × 10⁻¹⁵ rad. The laser and optical reference unit directions agreed within 1.43 × 10⁻¹⁵. The rigid aircraft-to-payload transform stayed constant. Ideal payload up remained aligned with world up and heading followed aircraft body forward. A one-tick shift makes translation agreement worse by about a decimetre in every case.

## Actual payload-reference motion

Roll, pitch and heading entries are spreads, with heading computed circularly. Tilt is the AHRS up vector against world up. Angular rate is derived from adjacent actual rotations. Translation is path length of the reference origin, including carrier motion.

| Case | A roll / pitch / heading spread (°) | Tilt RMS (°) | A angular speed RMS / p95 (°/s) | Actual relative travel / rate maxima (° / °/s) | A / C origin path length (m) |
|---|---|---:|---|---|---|
| E1 rigid | 8.915 / 0.043 / 103.057 | 13.969 | 10.238 / 15.160 | 0 / 0 | 1541.009 / 1540.988 |
| E2 ideal | 0 / 0 / 103.057 | 0 | 9.270 / 15.102 | 22.609 / 8.139 | 1540.698 / 1540.677 |
| E3 rigid | 3.730 / 0.967 / 3.916 | 4.797 | 4.162 / 7.213 | 0 / 0 | 851.817 / 851.814 |
| E4 approximate | 0.635 / 0.097 / 3.937 | 0.643 | 2.577 / 4.982 | 10.266 / 8.074 | 851.805 / 851.801 |

E4 recorded zero travel- or rate-limited ticks. It stayed within the unchanged 35° and 90°/s limits. The actual A and C increments agree with the A4b replay to the shown precision. The fixed-heading saturation demonstration remains the A4b offline experiment.

Time-aligned A7 p95 increments are listed as translation magnitude in metres / rotation angle in degrees. The JSON includes RMS, p95, maxima and pair counts. Both rectangle runs have 1,538 / 3,077 / 6,155 pairs. Both straight runs have 897 / 1,795 / 3,591 pairs.

| Case and frame | 15 Hz | 30 Hz | 60 Hz |
|---|---|---|---|
| E1/E2 aircraft B | 1.00000 / 1.01070 | 0.50000 / 0.50544 | 0.25000 / 0.25268 |
| E1 A | 1.00382 / 1.01070 | 0.50191 / 0.50544 | 0.25096 / 0.25268 |
| E1 C | 1.00378 / 1.01070 | 0.50189 / 0.50544 | 0.25095 / 0.25268 |
| E2 A | 1.00329 / 1.00712 | 0.50165 / 0.50350 | 0.25082 / 0.25170 |
| E2 C | 1.00325 / 1.00712 | 0.50163 / 0.50350 | 0.25082 / 0.25170 |
| E3/E4 aircraft B | 1.00567 / 0.48005 | 0.50275 / 0.24098 | 0.25139 / 0.12020 |
| E3 A | 1.00597 / 0.48005 | 0.50290 / 0.24098 | 0.25147 / 0.12020 |
| E3 C | 1.00602 / 0.48005 | 0.50290 / 0.24098 | 0.25147 / 0.12020 |
| E4 A | 1.00593 / 0.33328 | 0.50288 / 0.16607 | 0.25146 / 0.08304 |
| E4 C | 1.00598 / 0.33328 | 0.50287 / 0.16607 | 0.25146 / 0.08304 |

## Clearance and external screenshots

The fixed-wing PROTO's lowest airframe point is the capsule envelope at body `z=-0.44 m`. The configured pivot is at −0.50 m and the rotating payload offset is 0.08 m. The 0.19 × 0.19 × 0.06 m housing has a worst-case upper body-Z bound of −0.464 m for any combined-axis rotation in the 35° cone. The nominal housing top is −0.55 m. Using the camera's 0.10 m forward lever at full travel, the camera center stays below −0.508 m and the optical and laser axes have a body-Z component at most −cos(35°), so their centerlines remain below the aircraft mesh. The glyph sphere and rod have upper bounds of about −0.481 m and −0.496 m. The ideal banked case reached 22.61° of relative travel, within this analytic screen. The check applies to the supplied default geometry, including combined bank and pitch. Ideal mode at arbitrary angles and custom mounts require their own screen. No offsets or response values were changed.

The on-flight following viewpoint captures the bank and disturbed flight but largely hides the underside. The views below were rendered separately in frozen Webots inspection scenes, restoring the verified B pose and actual relative Q at the indicated tick. They show the cyan payload reference housing and yellow optical-axis marker from below. The pivot is a scene frame and the visible housing represents only the assembly, without a drawn mechanical linkage. The axis marker is inspection geometry and should be removed for sensor integration. Full image-footprint and range-hit self-occlusion remain FW-A5 work. These are external observer images.

- [Rigid at 12 s, bank −20.57°](rigid-bank.jpg)
- [Ideal at the same aircraft pose](ideal-bank.jpg)
- [Approximate at 11.2 s during the gust, bank −5.89°](approximate-gust.jpg)

## Reproduction and regression

Run the following from the repo root with a Webots display. The inspection renders use static worlds and do not add flight experiments.

```bash
export PYTHONPATH="src/webot_package:${PYTHONPATH:-}" PYTHONDONTWRITEBYTECODE=1
out=$(mktemp -d)
bash docs/vslam-fw-a4c/reproduce.sh "$out"
python3 tools/analysis/validate_slam_payload_webots.py "$out" "$out/evidence" \
  --calm-baseline /tmp/fw-a3b/calm-after.jsonl \
  --disturbed-baseline /tmp/fw-a3d-live/e1.jsonl
python3 tools/analysis/render_slam_payload_pose.py "$out/e1.jsonl" 1500 "$out/rigid-bank.jpg"
python3 tools/analysis/render_slam_payload_pose.py "$out/e2.jsonl" 1500 "$out/ideal-bank.jpg"
python3 tools/analysis/render_slam_payload_pose.py "$out/e4.jsonl" 1400 "$out/approximate-gust.jpg"
```

108 automated tests passed. The 99 A4b regression instances ran from `test_slam_payload.py`, `test_fixed_wing_model.py`, `test_fixed_wing_guidance.py`, `test_fixed_wing_webots_mission.py`, `test_fixed_wing_wind.py`, `test_fixed_wing_disturbance.py`, `test_mission_results.py`, `test_mission_motion.py` and `test_mission_runner.py`. The nine new cases in `test_slam_payload_webots.py` exercised disabled and named dry-runs, unsupported and invalid inputs, byte staging, a noncommuting geometry/read-back fixture, same-time step ordering and rejected aircraft, payload or scene-read-back candidates. An offline common export of E4 classified the result `valid_complete` with no issues. Pre-slice source hashes confirm that aircraft dynamics, guidance, disturbance, payload mathematics, multirotor, estimator source and the original aircraft PROTO retained their bytes.

Files added or updated in this slice:

- Added `src/webot_package/webot_package/slam_payload_webots.py`; updated `fixed_wing_webots.py`, `slam_payload_config.py`, `mission_runner.py` and `mission_results.py` in that package.
- Added `src/webot_package/test/test_slam_payload_webots.py`, `tools/analysis/validate_slam_payload_webots.py` and `tools/analysis/render_slam_payload_pose.py`.
- Updated `docs/adr/independent-slam-payload.md`, `docs/contracts/slam-payload-v1.md`, `docs/contracts/aerial-experiment-result-v1.md` and `docs/guides/unified-mission-execution.md`.
- Added `REPORT.md`, `ACCEPTANCE.md`, `reproduce.sh`, `pose-validation.json`, `payload-motion.svg`, `rigid-bank.jpg`, `ideal-bank.jpg` and `approximate-gust.jpg` under `docs/vslam-fw-a4c/`.

## FW-A5a handoff

Attach device nodes beneath C, A and L with fixed local conversions. The Webots Camera's device +X forward maps to C +Z optical forward, while L's beam convention already uses +X. A dedicated platform-attached InertialUnit belongs at A and inherits payload motion. Reuse the legacy device types, CameraInfo calibration conventions, orientation adapter and laser validity knowledge where applicable. Keep the single native Supervisor step owner. Sample only after the coherent candidate step and associate each acquisition with its actual committed tick. Preserve the Mavic controller's aircraft AHRS.

FW-A5b still needs effective acquisition rates, acquisition and readout timestamps, pixel projection checks, laser no-hit validity, truth publication, and altitude and external-aid origin handling. **Outcome A supports GO for FW-A5a** with the validated mount geometry and the demonstrated calm and moderate aircraft conditions.
