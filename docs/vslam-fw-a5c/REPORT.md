# FW-A5c · Independent physical multirotor payload

**Native integration scope.** The physical Mavic can carry the common SLAM camera, dedicated payload AHRS and laser assembly with rigid or stabilized mounting. The native path keeps the aircraft controller and its AHRS intact. No completed FW-A5b ROS adapter, CameraInfo or synchronized topic evidence exists in this checkout. Estimator-facing ROS validation and LocalSLAM integration remain gated on FW-A5b.

[Acceptance plan](ACCEPTANCE.md) · [Native sensor contract](../contracts/slam-payload-sensors-v1.md) · [Attachment contract](../contracts/slam-payload-v1.md#physical-multirotor-attachment)

## Attachment and configuration

The audited Earth keeps the original Mavic PROTO, body-root InertialUnit, GPS and gyro, articulated legacy camera slot and original motor commands. The optional payload adds one subtree under the existing Mavic `bodySlot`. The aircraft is a Supervisor only in this opt-in native mode. Its code reads the physical body and writes one relative mount field. The legacy ROS and ordinary native launch paths stay on their prior workflow. The separate payload AHRS does not feed flight control. [Pinned Mavic PROTO and bodySlot](https://raw.githubusercontent.com/cyberbotics/webots/R2023a/projects/robots/dji/mavic/protos/Mavic2Pro.proto)

```text
physical Mavic body B
├─ aircraft-root flight AHRS, gyro and GPS
├─ legacy articulated cameraSlot
└─ bodySlot → PAYLOAD_MOUNT M → SLAM_ADJUSTABLE Q → SLAM_PAYLOAD P
     ├─ SLAM_AHRS A / inertial origin I
     ├─ SLAM_CAMERA_OPTICAL C
     └─ SLAM_LASER L
```

The packaged `mc-mavic` attachment places the pivot at `[0.16, 0, −0.09]` m in body FLU, with a nominal `[0,0,−0.04]` m rotating offset. The default camera and laser origin is 0.26 m forward and 0.13 m below B at level trim. This places the camera/beam ahead of the original articulated assembly and low enough for the downward view. At the 35° mount travel cone the camera remains forward of x=0.219 m, past the front propeller center plus its 0.12 m collision radius. The nominal origin can be within minimum range at ground contact. This native placement is for airborne measurements. Below-range startup returns carry explicit invalid status. No added payload solid, mass, collision shape, thrust or joint was introduced. [Geometry source](https://raw.githubusercontent.com/cyberbotics/webots/R2023a/projects/robots/dji/mavic/protos/Mavic2Pro.proto)

The standalone mount response and sensor assembly are reused, including the common internal 0.10 m camera lever, co-located optical-axis laser, 0.20 s response, 35° cone and 90°/s rate. Named and custom mounts select their modes, heading policies, response limits and assembly. Multirotor pivot and pivot-to-P offset come from the packaged attachment rather than the authored fixed-wing pivot. Both launchers accept the shared sensor profiles, the IMU error profile and independent seed. Exact config bytes are staged, and the unified manifest records source digests, resolved attachment, mount policy, periods, enabled streams, output location and ROS status. Both the velocity and unified executors passed payload-enabled dry-run. The runtime campaign exercised the velocity executor, including its mixed stationary actions and tangent-heading turns.

## Physical step, acquisition and native inertial sources

The original native controller is the step owner. With B observed at k, it evaluates the next common Q command and writes that field before the step to k+1. The returned actual B and the verified read-back of M/P/A/C/L at k+1 are the authority for that tick. The sidecar records the input body tick, commanded Q, actual relative rotation, actual poses and target evaluated for the current body orientation. Ideal mode on this platform therefore holds a previous-body target. Sensor time remains tied to actual pose, with the common centered IMU stamped one tick before availability. The first probe run exposed an extra read after guidance had already published the terminal record. Stopping sidecar acquisition at that existing boundary resolved it. The successful campaign reused the fresh aircraft-only baseline and reran the rigid case.

The InertialUnit provides native payload XYZW orientation. Camera and laser use the A5a optical and beam conversions. The raw native devices are diagnostic probes. The native gyroscope on this physical carrier reports carrier angular velocity expressed in the sensor axes, which omits independent mount rotation. The native accelerometer and centered pose reference can differ across contact impulses and finite-difference intervals. Both production raw channels retain the validated A5a centered kinematic source, including actual lever-arm acceleration, gravity projection and relative mount motion. The raw source uses adjacent committed poses and leaves the first and last derivative endpoints unavailable. Its startup samples include physical spawn settling, which can generate large discrete force spikes. Use those as contact transients, with no calibrated vibration or saturation claim. Native probe observations and the simulated MEMS truth remain independent diagnostics.

Both simulator platforms now use common payload frames, MEMS acquisition profiles, deterministic seed semantics and the same sensor record contract. Fixed wing knows the aircraft candidate before the step. Multirotor uses causal held input. It keeps `<log>.payload.jsonl` as a sidecar and the original aircraft log semantics. The existing GPS/altitude and flight-control attitude remain aircraft-origin. No auxiliary measurement has been relabeled as payload-origin.

## Runtime evidence and decision

**Outcome A for native multirotor operation. NO-GO for estimator-facing integration until FW-A5b validates the shared ROS adapter, calibration and timestamp/frame contract.** The four physical Webots flights ran with LocalSLAM and GlobalSLAM disabled. [Machine-readable validation](validation.json) · [Diagnostic plot](payload-motion.svg)

| Run | Mission and payload mode | Terminal time | Camera / AHRS / IMU / laser |
|---|---|---:|---:|
| E0 | 5 m/s mixed stop, hover and resume, legacy | 104.256 s | — |
| E1 | Same mission, rigid, ideal IMU | 104.256 s | 3,258 / 13,032 / 13,031 / 2,606 |
| E2 | Same mission, approximate stabilization, ideal IMU | 104.256 s | 3,258 / 13,032 / 13,031 / 2,606 |
| E3 | 5 m/s tangent-heading, two laps at 30 m radius, approximate stabilization, default MEMS | 109.480 s | 3,421 / 13,685 / 13,684 / 2,737 |

All reached the directed final gate. E1 exactly matches all 13,032 E0 aircraft records. E2 retains the same record count, times, flags, phase transitions and terminal event. Its maximum component differences are 5.75 × 10⁻⁸ m for position, 3.72 × 10⁻⁸ m/s for velocity, 9.88 × 10⁻⁹ rad for controller attitude, 3.20 × 10⁻⁸ m/s for velocity command and 1.76 × 10⁻⁷ rad/s for body angular velocity. We used a 10⁻⁶ absolute threshold on floating control and state fields to distinguish numerical variation from a physical change. E0 tracking RMS cross-track error was 2.81 cm, and E2 per-tick cross-track deltas stayed below 1.55 × 10⁻⁸ m. The E0 tracking altitude envelope was 44.915–45.451 m ENU, shared by E1 and E2 to the comparison precision. E3 tracked its different route at 1.31 cm cross-track RMS and 45.382–45.461 m ENU in tracking. It has no matched run in this campaign.

For E1 versus E2, aircraft roll and pitch spreads were 1.234° and 8.978°. The payload spreads went from 1.234° and 8.978° to 0.141° and 0.531°, and payload tilt RMS fell from 12.379° to 0.550°. Circular heading spread stayed at 69.12° in both, in line with aircraft-following yaw. E2 committed mount travel reached 20.044°, and relative slew reached 30.468°/s. E3 reached 20.380° and 30.468°/s. Neither flight activated a mount limit. In E2 the instantaneous target residual was 0.551° RMS. Measured against the previous input target it was 0.529°, reflecting response bandwidth, and the one-tick relative target change was 0.078° RMS. These angular norms are correlated. At the 30 Hz comparison interval, E1/E2 payload-origin translation RMS was 0.10654/0.10653 m and camera-origin translation RMS was 0.10655/0.10654 m.

The default periods are 32 ms camera, 8 ms AHRS and raw IMU, and 40 ms laser. Camera, laser and AHRS samples reference their committed tick. The first centered IMU sample references tick 1 and is available at tick 2. The final tick supplies the next endpoint for the final delivered IMU sample. All streams kept sequential acquisition identifiers and their declared periods. Maximum attachment read-back error was 7.58 × 10⁻⁹ across position in metres and angle in radians. Payload AHRS geodesic error stayed below 6.13 × 10⁻¹³ rad across all modes flown.

The recomputed ideal inertial component RMS residual was below 2 × 10⁻¹⁵ in the corresponding SI units. E1/E2 ideal angular-speed RMS was 0.177/0.173 rad/s and p95 was 0.411/0.410 rad/s. Specific-force RMS was 11.179/11.182 m/s² including startup, and p95 was 10.105/10.106 m/s². The machine-readable summary includes gravity projection, carrier translation and lever-arm statistics. Native gyro matched the carrier angular-velocity projection within 1.78 × 10⁻¹⁵ rad/s, while its p95 residual against the centered payload source rose from 0.0023 rad/s in E1 to 0.104 rad/s in E2. Native accelerometer p95 discrepancy was 0.0107/0.0158 m/s² in E1/E2, with an E2 peak of 831.35 m/s² at spawn contact. This establishes the source limitation even though both physical native channels were active.

E3 used the default independent seed 42. The gyro bias moved from [−0.003237, 0.001560, 0.005675] to [−0.002809, 0.001776, 0.005462] rad/s. Accelerometer bias moved from [−0.050429, 0.193874, −0.071984] to [−0.052687, 0.193605, −0.072110] m/s². White-noise RMS by axis was [0.002796, 0.002802, 0.002777] rad/s and [0.022317, 0.022512, 0.022361] m/s², respectively. The reconstructed ideal plus bias plus white exactly matched the emitted measurements.

Camera samples are native 400 × 240 PNGs. The inspected ground views show the orientation change expected from rigid pitch and no aircraft or attachment occlusion in the sampled airborne frames. The laser beam and optical +Z coincide in read-back. Median valid slant range was 29.16, 28.76 and 29.71 m for E1–E3. Each run had 77 below-minimum startup readings and valid samples thereafter, including the banked E3 turns. The imagery establishes clearance for these samples and the beam/range evidence covers the flown cases.

[Hover, E2](hover.png) · [Matched straight flight, E1 rigid](rigid.png) · [Matched straight flight, E2 stabilized](stabilized.png) · [Banked turn, E3](turn.png)

## Reproduce

```bash
out=$(mktemp -d)
bash docs/vslam-fw-a5c/reproduce.sh "$out"
PYTHONPATH=src/webot_package PYTHONDONTWRITEBYTECODE=1 \
  python3 tools/analysis/validate_multirotor_payload.py "$out" "$out/evidence"
```

Use a working Webots display for the camera cases. The existing Mavic ROS path remains available. The native multirotor profile examples are in the [execution guide](../guides/unified-mission-execution.md#physical-multirotor-independent-payload).

## Regression and files

142 selected test instances passed. Suites were `test_multirotor_payload`, `test_slam_payload_webots`, `test_slam_sensors`, `test_slam_payload`, `test_mission_runner`, `test_multirotor_mixed`, `test_multirotor_guidance`, `test_multirotor_reference`, `test_mission_results`, `test_mission_motion`, `test_fixed_wing_model`, `test_fixed_wing_guidance`, `test_fixed_wing_webots_mission`, `test_fixed_wing_wind` and `test_fixed_wing_disturbance`. The new tests cover causal pose composition, nonphysical staging, native launcher preflight for both executors, and default MEMS selection without launching Webots.

Added `src/webot_package/webot_package/multirotor_payload.py`, `payload_resources/attachments/mc-mavic.json`, `src/webot_package/test/test_multirotor_payload.py` and `tools/analysis/validate_multirotor_payload.py`. Updated `src/webot_package/webot_package/{multirotor_webots,mission_runner,mission_results,slam_payload_webots}.py`, the `mc_a4a` controller entry point, package resources in `setup.py`, and the existing launcher rejection test. Updated the independent payload ADR, both payload contracts and the execution guide. This directory holds the report, acceptance criteria, reproduction script, measured summary and diagnostic images/plot.

## Follow-on

The [FW-A5b report](../vslam-fw-a5b/REPORT.md) records the subsequent ROS integration and its independent estimator-interface decision.
