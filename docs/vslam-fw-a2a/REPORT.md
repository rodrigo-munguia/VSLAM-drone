# VSLAM-FW-A2a — Fixed-wing platform and deterministic visual integration

**Status:** PASS · **GO for FW-A2b**  
**Validated runtime:** Webots R2025a, Python native Supervisor  
**Baseline:** [FW-A0 audit](../vslam-fw-a0-audit.md) · [FW-A1 report](../vslam-fw-a1-report.md) · [Platform ADR](../adr/fixed-wing-webots-platform.md)

## Executive summary

The fixed-wing platform launches independently from the source tree and reuses an existing Earth environment. In Webots R2025a, all six flight fixtures completed at 8 ms per tick. Across 8,756 primary samples, the applied translation and global position matched the model to the precision of the logged values, with a maximum rotation error of 6.37 × 10⁻¹⁶ rad. Visual captures show straight flight, both signs of bank, climb and descent. The FW-A1 suite passed all 12 tests, and the unchanged Mars multirotor launch connected and published an IMU sample.

## Platform and environment selection

Run from the repository root. The fixed-wing launcher uses the installed Webots executable and the package source directly.

```bash
# Fixed wing, default Earth scene, visible 10-second eastbound fixture
PYTHONPATH=src/webot_package python3 -m webot_package.fixed_wing_webots \
  --fixture east --log /tmp/fw-east.jsonl --images /tmp/fw-images

# Same aircraft, alternate environment
PYTHONPATH=src/webot_package python3 -m webot_package.fixed_wing_webots \
  --environment earth_aerial_probe_20.wbt --fixture east --log /tmp/fw-probe.jsonl

# Existing integrated workflow, default multirotor on Mars
./launch2.sh

# Explicit existing multirotor simulator launch in the sourced ROS workspace
ros2 launch webot_package robot_launch.py world:=mars.wbt
```

The fixed-wing launcher stages a temporary Webots project. It replaces the single terminal Mavic instance and its declaration, substitutes the fixed-wing viewpoint, and links the existing environment assets. The source worlds are read-only inputs. The default [Earth world](../../src/webot_package/worlds/earth_aerial.wbt) reuses its 500 × 500 m heightfield, orthophoto, buildings, trees, and marker. A second run used [Earth probe 20](../../src/webot_package/worlds/earth_aerial_probe_20.wbt). Its eastbound trace was byte-identical to the default Earth's.

The renderer accepts the audited Earth-world layout, including an explicitly ENU world, one top-level Viewpoint, a terminal Mavic block and a timestep that matches the model. Existing world basenames and compatible absolute paths are supported. The default fixture tracks stayed at least 30 m inside the terrain footprint at the aircraft center. The lowest center altitude was 53.49 m. A static scan found a maximum terrain or primitive top of 22.073 m. Allowing 4 m for the illustrative geometry leaves more than 27 m of vertical clearance. The selection mechanism requires no changes to shared launch, package installation, multirotor defaults, or Zaca.

## Aircraft and pose contract

The native [airframe PROTO](../../src/webot_package/protos/FixedWingKinematic.proto) uses a capsule fuselage, orange nose, recognizable tail, and green left and orange right wing tips. The nose lies on body +X, green on +Y, and the vertical fin on +Z. The Robot has no `Physics` or aircraft collision geometry. Its synchronous native controller owns the pose and delegates kinematics to the existing FW-A1 model. The empty `PAYLOAD_MOUNT` Pose is a future attachment point. Rigid and two-axis stabilized installations can be added below it while keeping aircraft dynamics independent and camera, AHRS and rangefinder fixed to the future payload frame.

The [adapter](../../src/webot_package/webot_package/fixed_wing_webots.py) loads the [fixture configuration](../../src/webot_package/resource/fixed_wing_a2a.json), initializes airborne, and issues piecewise-constant model commands. The Webots world uses X east, Y north and Z up. The modeled active row-major FLU-to-ENU rotation is converted through a quaternion to Webots axis-angle. No axis swap is applied to the aircraft. The conversion also passed 40 local matrix round trips covering zero and rotations near ±π, with a maximum Frobenius residual of 6.38 × 10⁻¹⁶. The separate visualization Viewpoint aims along its local +X with +Z up. It is translated at a fixed ENU offset each rendered tick so the image retains an external view of aircraft pitch and bank. [Webots Supervisor reference](https://cyberbotics.com/doc/reference/supervisor), [R2025a Viewpoint implementation](https://github.com/cyberbotics/webots/blob/R2025a/src/webots/nodes/WbViewpoint.cpp)

## Runtime pose and timing

Tick 0 is the world-authored trim pose, read before stepping at Webots time zero. From tick k to k+1, the controller advances the model once, queues translation and rotation for k+1, calls the synchronous 8 ms Webots step, and reads the committed fields and global pose at the returned boundary. The logger records both clocks, issued command, model state and rotation, field translation and axis-angle, and global read-back. No timestamp correction is applied. The [trace verifier](../../tools/analysis/validate_fixed_wing_a2a.py) checks contiguous tick numbers, computes independent matrix and position errors, and compares each pose against the deliberately wrong previous-tick model position. [Webots synchronous controllers](https://cyberbotics.com/doc/reference/robot)

| Measure across six primary runs | Measured |
|---|---:|
| Completed intervals and recorded boundaries | 8,750 intervals · 8,756 samples |
| Maximum model-to-field and model-to-global translation error | 0 m for both at logged precision |
| Maximum global rotation geodesic error | 6.37 × 10⁻¹⁶ rad |
| Maximum deviation from the model or expected tick time | 1.32 × 10⁻¹² s |
| Smallest error when comparing with the previous model tick | 0.080032 m |
| Largest adjacent pose increments | 0.199516 m and 0.00569515 rad |

Position and rotation passed the 10⁻⁵ m/rad thresholds. No duplicate or missing tick was observed. The rendered transition run and a separate nonrendering run produced byte-identical 1,751-row traces, including Webots read-back. The simulator's main viewport is outside the pose and time acceptance criteria.

### Command fixtures

| Fixture | Duration · samples | Actual Webots result |
|---|---:|---|
| East | 10 s · 1,251 | +150.000000 m east, zero cross-track and height change, heading 0°. |
| North | 10 s · 1,251 | +150.000000 m north, zero cross-track and height change, heading +90°. |
| Left | 8 s · 1,001 | −25° wind-axis bank, left wing lower, final body heading +141.182°, endpoint (31.799, +86.749, 55.000) m. |
| Right | 8 s · 1,001 | +25° wind-axis bank, right wing lower, final body heading −141.182°, endpoint (31.799, −86.749, 55.000) m. |
| Transitions | 14 s · 1,751 | Roll-in, reversal and roll-out with climb/descent. Altitude range 53.488–60.224 m. Read-back body pitch +8.804° at 3 s and −2.793° at 8 s. |
| Speed | 20 s · 2,501 | 10 m/s trim toward 25 m/s, with first and final intervals measuring 10.0040 and 24.9395 m/s. Altitude held 55 m. |

### Visual inspection

The following Webots viewport captures were inspected, separate from numerical acceptance. The left-bank capture shows the green tip down, and the right-bank capture shows the orange tip down. The transition captures show the fuselage and tail during climbing right bank and descending left bank. The displacement and pitch signs were also verified from the read-back poses. The images are representative views rather than sensor frames or pixel-level timing evidence.

- [Straight eastbound at 6 s](east-0750.jpg)
- [Left turn at 3 s](left-0375.jpg) · [Right turn at 3 s](right-0375.jpg)
- [Climb at 3 s](transitions-0375.jpg) · [Descent at 8 s](transitions-1000.jpg)

### Reproduce the runtime checks

```bash
export PYTHONPATH=src/webot_package
out=/tmp/fw-a2a-replay
for fixture in east north left right transitions speed; do
  python3 -m webot_package.fixed_wing_webots --fixture "$fixture" --mode fast \
    --log "$out/$fixture.jsonl" --images "$out/images" || exit
done
python3 -m webot_package.fixed_wing_webots --fixture transitions --mode fast --no-rendering \
  --log "$out/transitions-replay.jsonl"
python3 -m webot_package.fixed_wing_webots --environment earth_aerial_probe_20.wbt \
  --fixture east --mode fast --no-rendering --log "$out/alternate.jsonl"
python3 tools/analysis/validate_fixed_wing_a2a.py "$out"
```

## Regression and remaining scope

- **FW-A1:** `PYTHONPATH=src/webot_package python3 -m unittest discover -s src/webot_package/test -p test_fixed_wing_model.py` passed all 12 existing tests. The model file and its tests needed no changes.
- **Multirotor:** `bash -n launch2.sh`, `launch2.sh --help`, and the installed ROS launch's `--show-args` passed. They exposed the existing Mars shell default and the existing ROS Earth-extended default, respectively. A startup smoke in a separate ROS domain ran `ros2 launch webot_package robot_launch.py world:=mars.wbt`. The existing `webot_robot` controller connected and `/imu` returned an `imu_link` sample stamped 0.488 s. The smoke used a 33 s watchdog and ended by deliberate SIGINT after the sample arrived. This validates startup and sensor publication. The integrated SLAM stack and multirotor flight behavior were outside the smoke.
- The tested environment adapter handles the compatible Earth-world layout. The launcher is source-tree based. The aircraft is illustrative and kinematic, with no collision model. The reported timing covers the Supervisor pose and read-back only. Webots rendered the existing marker with a texture-resizing warning. This did not affect acceptance.
- FW-A2b can use the verified pose boundary and separate platform entry point. Mission guidance, wind, payload dynamics, and sensor timing remain outside FW-A2a.

## Files delivered

| Created file | Role |
|---|---|
| `src/webot_package/webot_package/fixed_wing_webots.py` | Dedicated launcher, project staging and Supervisor adapter |
| `src/webot_package/controllers/fixed_wing_controller/fixed_wing_controller.py` | Native Webots entry point |
| `src/webot_package/protos/FixedWingKinematic.proto` | Illustrative FLU airframe and empty payload mount |
| `src/webot_package/resource/fixed_wing_a2a.json` | Model settings and deterministic command fixtures |
| `tools/analysis/validate_fixed_wing_a2a.py` | Runtime trace checks |
| `docs/vslam-fw-a2a/REPORT.md` | Runtime and compatibility evidence |
| `docs/vslam-fw-a2a/east-0750.jpg` | Straight-flight capture |
| `docs/vslam-fw-a2a/left-0375.jpg` | Left-turn capture |
| `docs/vslam-fw-a2a/right-0375.jpg` | Right-turn capture |
| `docs/vslam-fw-a2a/transitions-0375.jpg` | Climbing turn capture |
| `docs/vslam-fw-a2a/transitions-1000.jpg` | Descending turn capture |

No existing repository file was modified in FW-A2a.
