# Run a common aerial mission in Webots

Use `webot_package.mission_runner` from the repository root as the authoritative entry point for new experiments. It selects an existing native Webots executor from the V1 execution profile and your executor choice. The original dedicated commands remain available.

## Choose the four inputs

1. **Mission.** Author a V1 JSON route in registered ENU metres. Use `earth-aerial` and `world_up` for the audited Earth environments. Start with the [common rectangle](../contracts/examples/earth-rectangle.mission.json), [racetrack](../contracts/examples/earth-racetrack.mission.json), or [A4a straight example](../fixtures/vslam-mission-a4a/east.mission.json). The [mission contract](../contracts/aerial-mission-v1.md) defines coordinates, items and validation rules. Tangent joins and feasible speed/radius combinations matter.
2. **Profile.** The profile supplies platform, heading, speed semantics, requested speed and lifecycle. `--platform` optionally asserts the profile's platform. Select `--executor unified` explicitly for unified multirotor tracking, since both multirotor native executors consume the same V1 guidance kind.
3. **Configuration.** Choose a named [versioned configuration](../../src/webot_package/resource/mission_configurations) for the selected executor. The optional `--aircraft-config PATH` applies existing numeric FW-A1 model overrides on fixed wing only.
4. **Environment.** Select an audited world independently with `--environment`. The default is `earth_aerial.wbt`.

| Capability | Multirotor velocity | Multirotor unified | Fixed wing |
|---|---|---|---|
| Guidance profile | `continuous_holonomic` | `continuous_holonomic` | `continuous_fixed_wing` |
| Executor | `velocity`, multirotor default | `unified`, explicit | `fixed-wing`, fixed-wing default |
| Heading | Fixed absolute ENU or path tangent | Fixed absolute ENU | Aircraft-managed |
| Speed | Ground-horizontal | Ground-horizontal | Air-total |
| Native moving items | Lines, arcs, orbits, circuits, rounded waypoints in one block | Same constant-altitude subset | Same moving subset with feasible world-up altitude changes |
| Default named config | `mc-conservative` | `mc-unified` | `fw-default` |
| Audited environments | `earth_aerial.wbt`, `zaca/zaca_aerial.wbt` | `earth_aerial.wbt` | `earth_aerial.wbt`, `earth_aerial_probe_20.wbt`, `earth_aerial_a3d0_380_extended.wbt` |
| Lifecycle | Existing altitude and holonomic entry acquisition, braking and hold, simulator exit | Existing scheduled acquisition and braking, simulator exit | First-tangent airborne entry and simulator exit |

The native velocity executor supports mixed hover, stop/resume, multiple moving blocks with stationary boundaries, and explicit takeoff and landing on each registered pad. VTOL, arbitrary registrations and home-relative altitude remain deferred. Fixed-wing preflight checks the requested airspeed, path curvature and altitude envelope with FW-A1 and A3a. For example, the canonical rectangle is feasible at 15 m/s with its validated profile. The 25 m/s profile on the same 65 m turns fails the bank check.

`mc-conservative` passes through the original velocity defaults of 12° tilt, 2.5 m/s² acceleration and 0.85 m/s² vector slew. `mc-continuous` explicitly opts in to 25°, 4.5 m/s² and 1.30 m/s², with experimental speed and reference headroom enabled. The profile must declare **7 m/s internal horizontal reference maximum**; the actual mission target remains **at most 5 m/s**. Tangent profiles using this configuration enable geometric yaw-rate feedforward. Entry acquisition is still holonomic. A4e/A5 demonstrated 4–5 m/s continuous flight down to 30 m turn radius on the tested routes. `mc-unified` retains the previously tested fixed-heading configuration. The 3 m/s eastbound example below is compatible with its demonstrated envelope.

## Complete Earth multirotor flight

Use [the Earth full-flight mission](../fixtures/vslam-mission-a8b/earth-full-flight.mission.json) with the conservative 3 m/s profile. It climbs from the registered local pad, flies through a tangent line/arc join, settles and hovers, returns, and lands. The vehicle reference point at touchdown is 15.57 m world-up at XY `(0,0)`. The native executor arms after contact and settling are confirmed. An explicit landing completes after motor cutoff and sustained ground contact. Use the Zaca section below for the separate entrance pad and world-up datum.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export PYTHONPATH="$PWD/src/webot_package:${PYTHONPATH:-}"
export ROS_DOMAIN_ID=152 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
run=$(mktemp -d /tmp/mission-a8b.XXXXXX)
export ROS_LOG_DIR="$run/ros"

python3 -m webot_package.mission_runner \
  --mission docs/fixtures/vslam-mission-a8b/earth-full-flight.mission.json \
  --profile docs/fixtures/vslam-mission-a4a/mc-3.profile.json \
  --executor velocity --configuration mc-conservative \
  --environment earth_aerial.wbt --mode realtime --render \
  --payload slam-rigid --sensors slam-sensors-default \
  --ros-payload --ros-bag "$run/bag" --log "$run/flight.jsonl"
```

The existing result tool reads the complete native log, including committed vertical phases. The flight runner manages recording and simulator shutdown. Historical TXT plans and service-based sequencing remain available for compatibility.

## Registered Zaca flights

Select the ported world with --environment zaca/zaca_aerial.wbt and a mission registered to zaca-entrance/world_up. The [versioned site settings](../../src/webot_package/resource/mission_environments/) define the footprint, 25 m margin, 8 ms timestep, spawn and landing datum. The Zaca pad is at (0,0), with collision surface −17.809 m and aircraft touchdown reference −17.739 m. Earth commands retain the original datum and ±225 m bounds. Unknown worlds or mismatched registrations fail preflight.

The [A8c reproduction commands](../evidence/vslam-mission-a8c/REPORT.md#reproduction) preflight the rounded benchmark, run the separate compact Zaca flight, show it at real-time pacing, and normalize results. Subsequent SLAM scoring should prefer continuous tangent-heading flight with straight established preparation.

## Preflight and fly

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
export PYTHONPATH="src/webot_package:$PYTHONPATH"
export PYTHONDONTWRITEBYTECODE=1
o=/tmp/mission-a6a
e=docs/contracts/examples
a=docs/fixtures/vslam-mission-a4a
q="$e/earth-rectangle.mission.json"
run() { python3 -m webot_package.mission_runner "$@"; }

# Inspect the forward-oriented rectangle, including the effective invocation.
run --mission "$q" --profile docs/fixtures/vslam-mission-a5/tangent-5.profile.json \
  --configuration mc-continuous --log "$o/tangent.jsonl" --dry-run

# The same rectangle with fixed heading.
run --mission "$q" --profile docs/fixtures/vslam-mission-a4d/h3.profile.json \
  --configuration mc-continuous --mode fast --log "$o/fixed.jsonl"

# The same rectangle with tangent heading.
run --mission "$q" --profile docs/fixtures/vslam-mission-a5/tangent-5.profile.json \
  --configuration mc-continuous --mode fast --log "$o/tangent.jsonl"

# The same rectangle with fixed wing, optionally capturing an image at 8 s.
run --mission "$q" --profile "$e/fw-forward.profile.json" --configuration fw-default \
  --mode fast --render --images "$o/fw-images" --capture-at 8 --log "$o/fw.jsonl"

# Fixed wing in the alternative audited Earth probe world.
run --mission "$q" --profile "$e/fw-forward.profile.json" --environment earth_aerial_probe_20.wbt \
  --mode fast --no-rendering --log "$o/fw-probe.jsonl"

# Unified-reference fixed-heading straight at 3 m/s.
run --mission "$a/east.mission.json" --profile "$a/mc-3.profile.json" \
  --executor unified --configuration mc-unified --mode fast --log "$o/unified.jsonl"

# Unsupported stationary action. Expect an unsupported_capability diagnostic.
run --mission "$e/stopped-out-and-back.mission.json" --profile "$e/fw-forward.profile.json" \
  --dry-run --log "$o/rejected.jsonl"
```

Dry-run runs the same native preflight, including private world staging and geometry checks. It prints the resolved manifest, creates no requested output and starts no Webots process. Actual simulator availability, visual assets and physical tracking are runtime checks. Errors identify the unsupported option, item, frame or feasibility limit where available.

Use `--mode fast` or `--mode realtime`, and `--render` or `--no-rendering`. Without those options, each platform retains its native behavior: fixed wing renders in realtime, multirotor defaults to fast without rendering. `--images DIR --capture-at SECONDS` requires rendering and positive multiples of the 8 ms step. A desktop display may still be required by the Webots installation. `--webots PATH` selects an executable explicitly.

Press Ctrl-C or send SIGTERM to the launcher for cancellation. The dedicated handler receives the signal directly. Multirotor cancellation brakes into hold; fixed wing preserves the last committed airborne pose. Exit statuses are 0 for success, 1 for runtime failure, 2 for validation failure, and 130 for cancellation.

Each live run writes its ordinary native JSONL to `--log` and a separate resolved manifest to `<log>.manifest.json`; `--manifest` changes the latter path. The manifest includes input hashes, resolved native configuration, world, effective dedicated invocation and final status. Keep the authored files and world version identified by the hashes to reproduce the experiment. Experimental authorization is explicit in the named configuration, and incompatible authored profile values are rejected. Multirotor tuning flags remain available on the dedicated launcher. The unified interface supports only the documented explicit fixed-wing aircraft override.

Dedicated alternatives are `python3 -m webot_package.multirotor_webots` and `python3 -m webot_package.fixed_wing_webots`. The latter retains its fixture mode. Existing ROS launch and legacy `pointa` workflows continue through `./launch/stacks/webots_quad_integrated.sh` and existing ROS commands.

Native velocity collective compensation uses the same measured-attitude tilt bound as the selected horizontal authority, 12° for `mc-conservative` and 25° for `mc-continuous`. Add `--altitude-diagnostics` to a native velocity run to log applied collective compensation and altitude-reference updates. [Corrected flight evidence](../evidence/vslam-mission-a6b2/REPORT.md)

## Stop, hover and resume

The native multirotor velocity executor accepts V1 waypoints with `"arrival": "stop"` and timed `hover` items. A stop slows on approach, captures the authored location and verifies one continuous simulated second inside the stationary gate. The gate covers horizontal and altitude error (0.5 m each), horizontal and vertical speed (0.15 m/s each) and heading error (3°). Hover uses the authored `at` coordinates. Its simulation-time clock starts after settling and restarts after any out-of-tolerance sample, with bounded recovery. A final stationary action completes before the simulator exits.

Use fixed heading to retain the declared compass orientation. Path-tangent heading holds the arrival orientation through hover, then turns toward the next block's initial tangent before accelerating. The approach limits active speed using remaining distance. Short legs may never reach the authored cruise target, and mixed moving blocks under 3 m are rejected.

Use one constant `world_up` altitude from 35 to 75 m in the audited `earth-aerial` registration. Mixed actions require at least one moving block. Fixed-wing and unified-reference multirotor do not accept this stationary subset. Takeoff, landing, home-relative altitude and VTOL actions are outside the implemented subset.

From the repository root with the environment setup above, inspect the ordered actions and distances, then run the exact same V1 inputs. Dry-run validates the subset and geometry. The logged flight establishes physical feasibility.

```bash
o=/tmp/vslam-a6b
mkdir -p "$o"
run() { python3 -m webot_package.mission_runner "$@"; }
run --mission docs/fixtures/vslam-mission-a6b/mixed-resume.mission.json \
  --profile docs/fixtures/vslam-mission-a5/tangent-5.profile.json \
  --configuration mc-continuous --log "$o/mixed.jsonl" --dry-run

run --mission docs/fixtures/vslam-mission-a6b/mixed-resume.mission.json \
  --profile docs/fixtures/vslam-mission-a5/tangent-5.profile.json \
  --configuration mc-continuous --log "$o/mixed.jsonl" --mode fast
```

Try the [stopped out-and-back](../fixtures/vslam-mission-a6b/out-and-back.mission.json), [orbit followed by hover](../contracts/examples/orbit-and-inspect.mission.json), or [two timed hovers at distinct locations](../fixtures/vslam-mission-a6b/multiple-actions.mission.json). Use [the fixed-heading profile](../fixtures/vslam-mission-a4d/h3.profile.json) for fixed heading. The A6b out-and-back example uses the canonical route's horizontal coordinates and stop identities with an explicit 45 m world-up altitude.

## Fixed-wing constant wind

Pass `--disturbance fw-wind-w2` to either fixed-wing mission launcher for 4 m/s wind toward ENU east. Omit the option for default calm execution. The bundled eastward W0/W1/W2/W3 profiles are 0/2/4/6 m/s. An independent JSON path is also accepted, with exactly version 1, an id, and the three finite `mean_wind_enu_mps` components. The up component must be zero. The authored mission, profile and audited Earth world remain separate inputs.

```bash
export PYTHONPATH="src/webot_package:$PYTHONPATH"
python3 -m webot_package.mission_runner \
  --mission docs/contracts/examples/earth-rectangle.mission.json \
  --profile docs/contracts/examples/fw-forward.profile.json \
  --disturbance fw-wind-w2 --mode fast --no-rendering \
  --log /tmp/wind-rectangle.jsonl --dry-run
```

For execution, remove `--dry-run`. Nonzero wind requires level fixed-wing routes, positive track progress and sufficient bank and stall reserve. The run uses simulator-known constant wind. Inspect manifest disturbance provenance and the native `wind` and guidance `wind_reference` fields for actual air/ground separation and commanded crab. [Validated wind cases](../evidence/vslam-fw-a3b/REPORT.md)

## Fixed-wing gusts and turbulence

Use the same `--disturbance NAME_OR_JSON` option with a V2 profile. The default synthetic response is selected automatically for active fluctuations. It can be overridden independently. The following commands use the canonical rectangle at 15 m/s. For an isolated straight experiment, replace `$mission` in the helper with `docs/fixtures/vslam-mission-a4c/north-authority.mission.json`.

```bash
export PYTHONPATH="src/webot_package:$PYTHONPATH"
out=$(mktemp -d)
mission=docs/contracts/examples/earth-rectangle.mission.json
profile=docs/contracts/examples/fw-forward.profile.json
run() {
  local name=$1
  shift
  python3 -m webot_package.mission_runner --mission "$mission" --profile "$profile" \
    --mode fast --no-rendering --log "$out/$name.jsonl" "$@"
}
run calm
run constant --disturbance fw-wind-w2
run light --disturbance fw-disturbance-light
run moderate --disturbance fw-disturbance-moderate
run demanding-plan --disturbance fw-disturbance-demanding --dry-run
run alternate-seed --disturbance fw-disturbance-moderate --disturbance-seed 123
run custom --disturbance docs/fixtures/vslam-fw-a3c/custom-disturbance.json
run gust --disturbance fw-gust-only
run turbulence --disturbance fw-turbulence-only
run response-enabled --disturbance fw-disturbance-moderate --disturbance-response fw-response-default
run response-disabled --disturbance fw-disturbance-moderate --disturbance-response disabled
run inspect --disturbance fw-disturbance-moderate --disturbance-seed 123 --dry-run
```

Demanding-profile feasibility depends on the route and airspeed. The R65 rectangle at 15 m/s fails its mean-wind bank reserve at 6 m/s; the dry-run above demonstrates the rejection. For a wider route, try the existing A3b R160 circuit in the extended Earth environment with the same 15 m/s profile. Passing mean-wind preflight does not guarantee every seeded realization stays in the modeled envelope.

The [custom JSON example](../fixtures/vslam-fw-a3c/custom-disturbance.json) has all V2 keys. Wind and gust vectors use m/s in ENU and point toward the destination. Gust times are seconds from the simulator epoch; `gusts: []` disables gusts. Turbulence sigma is the stationary standard deviation of each axis and correlation time is in seconds. Set `turbulence.enabled` false to disable it. Seeds are unsigned 64-bit integers. The override changes only the stochastic sequence and leaves source bytes unchanged. The [response resource](../../src/webot_package/resource/disturbance_responses/fw-response-default.json) contains separate response time constants in seconds and limits in m/s, m/s², radians and radians/s. A custom response JSON can replace it. Use `disabled` to retain direct raw-wind advection with no direct attitude bias, while keeping existing geographical guidance. The staged source hashes, effective seed, response and mean-only guidance policy are visible in dry-run and the resolved manifest.

## Fixed-wing SLAM payload attachment

Omit `--payload` for the existing aircraft-only scene and trace. Both fixed-wing mission entry points accept a packaged mount name or a custom V1 JSON path. Payload selection is independent of aircraft, world, mission, disturbance and seed. Multirotor payload selection is described in the physical multirotor section below.

From the repository root, with the existing Webots display available:

```bash
export PYTHONPATH="src/webot_package:${PYTHONPATH:-}" PYTHONDONTWRITEBYTECODE=1
out=$(mktemp -d)
rectangle=docs/contracts/examples/earth-rectangle.mission.json
straight=docs/fixtures/vslam-fw-a3d/north-long.mission.json
profile=docs/contracts/examples/fw-forward.profile.json
run() {
  local name=$1 mission=$2
  shift 2
  python3 -m webot_package.mission_runner --mission "$mission" --profile "$profile" \
    --configuration fw-default --log "$out/$name.jsonl" --mode fast --no-rendering "$@"
}
run aircraft-only "$rectangle"
run rigid "$rectangle" --payload slam-rigid
run ideal "$rectangle" --payload slam-ideal-stabilized
run approximate "$rectangle" --payload slam-stabilized
run fixed-heading "$rectangle" --payload slam-stabilized-fixed-heading
run custom "$rectangle" --payload docs/fixtures/vslam-fw-a4b/custom-payload.json
run inspect "$rectangle" --payload slam-stabilized --dry-run

wind=(--environment earth_aerial_a3d0_380_extended.wbt
      --disturbance fw-disturbance-moderate --disturbance-seed 42)
run wind-rigid "$straight" "${wind[@]}" --payload slam-rigid
run wind-approximate "$straight" "${wind[@]}" --payload slam-stabilized
```

For a viewport capture, use `--mode realtime --render --images DIR --capture-at 12` with the unified launcher in place of the helper's fast and no-rendering options. The dedicated `python3 -m webot_package.fixed_wing_webots` accepts `--payload` and `--dry-run` with `--mission` and `--profile`. Its rendering flag is `--no-rendering` when a display capture is unnecessary, and rendering is on by default.

The unified manifest and native header record the resolved mount and assembly, source paths, original-byte hashes and range-initializer geometry classification. The native per-tick `payload` field contains verified reference poses from the attached scene. These are geometric attachment diagnostics. Camera images, AHRS measurements, laser ranges and estimator streams belong to later work. [Payload configuration reference](../contracts/slam-payload-v1.md#configuration-and-integration) · [Runtime evidence](../evidence/vslam-fw-a4c/REPORT.md)

## Fixed-wing native payload sensor recording

Run from the repository root. The camera requires a working Webots rendering display. The inertial-only profile can use `--no-rendering`. Use fresh output paths. This records native measurement evidence and PNGs alongside the normal mission log. ROS publication and CameraInfo calibration are FW-A5b work.

```bash
export PYTHONPATH="src/webot_package:${PYTHONPATH:-}" PYTHONDONTWRITEBYTECODE=1
out=$(mktemp -d)
mission=docs/fixtures/vslam-mission-a4c/north-authority.mission.json
profile=docs/contracts/examples/fw-forward.profile.json
run() {
  local name=$1
  shift
  python3 -m webot_package.mission_runner --mission "$mission" --profile "$profile" \
    --configuration fw-default --mode fast --log "$out/$name.jsonl" "$@"
}
rigid=(--payload slam-rigid)
all=(--sensors slam-sensors-default --render)
run aircraft-only --no-rendering
run pose-only "${rigid[@]}" --no-rendering
run rigid "${rigid[@]}" "${all[@]}"
run stabilized --payload slam-stabilized "${all[@]}"
run ideal "${rigid[@]}" "${all[@]}" --imu-profile imu-ideal
run low-noise "${rigid[@]}" "${all[@]}" --imu-profile imu-mems-low-noise
run nominal "${rigid[@]}" "${all[@]}" --imu-profile imu-mems-nominal
run demanding "${rigid[@]}" "${all[@]}" --imu-profile imu-mems-demanding
run custom-imu "${rigid[@]}" "${all[@]}" --imu-profile docs/fixtures/vslam-fw-a5a/custom-imu.json
run seed123 "${rigid[@]}" "${all[@]}" --imu-seed 123
run custom-rates "${rigid[@]}" --sensors docs/fixtures/vslam-fw-a5a/custom-sensors.json --render
run ahrs-range "${rigid[@]}" --sensors slam-sensors-ahrs-range --render
run inertial-only "${rigid[@]}" --sensors slam-sensors-inertial-only --no-rendering
run inspect "${rigid[@]}" "${all[@]}" --dry-run
```

The last command shows the automatically selected `imu-mems-nominal` profile without creating an output directory or launching Webots. The same sensor switches are supported by the dedicated `webot_package.fixed_wing_webots` mission launcher. See the [recording contract](../contracts/slam-payload-sensors-v1.md) for timing and validity and the [campaign commands](../evidence/vslam-fw-a5a/REPORT.md#reproduce) for the 850 m disturbed baseline.

## Physical multirotor independent payload

The audited Earth native multirotor supports the same optional payload and acquisition selectors. Existing commands without these options retain the legacy scene. Enable rendering for camera acquisition. Use a fresh log path. The original native aircraft log is accompanied by `<log>.payload.jsonl` and, for camera acquisition, `<log>.sensors/`.

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
export PYTHONPATH="$PWD/src/webot_package:${PYTHONPATH:-}"
out=$(mktemp -d)
python3 -m webot_package.mission_runner \
  --mission docs/fixtures/vslam-mission-a4e/left30-two-laps.mission.json \
  --profile docs/fixtures/vslam-mission-a5/tangent-5.profile.json --configuration mc-continuous \
  --payload slam-stabilized --sensors slam-sensors-default --mode fast --render \
  --log "$out/mavic.jsonl"
```

Omit the sensor selector for pose-only attachment. Select `slam-rigid` for a rigid payload, or add `--imu-profile imu-ideal` for an error-free inertial control. Named and custom sensor and error profiles use the same schema as fixed wing, with the default nominal error model. Add `--dry-run` to view the platform attachment and held-input policy. Linux Webots rendering still requires a usable display. Use the common ROS payload and recording switches described below.

The following commands use the same shell setup and output directory. The runtime examples use the velocity executor. The unified-reference executor also accepts the attachment on missions compatible with `mc-unified`.

```bash
mission=docs/fixtures/vslam-mission-a6b/mixed-resume.mission.json
tangent=docs/fixtures/vslam-mission-a5/tangent-5.profile.json
fixed=docs/fixtures/vslam-mission-a4d/h3.profile.json
mc_payload_run() {
  local name=$1 profile=$2
  shift 2
  python3 -m webot_package.mission_runner --mission "$mission" --profile "$profile" \
    --configuration mc-continuous --mode fast --log "$out/$name.jsonl" "$@"
}
sensors=(--sensors slam-sensors-default --render)
mc_payload_run legacy "$tangent" --no-rendering
mc_payload_run rigid "$tangent" --payload slam-rigid "${sensors[@]}"
mc_payload_run ideal-mount "$tangent" --payload slam-ideal-stabilized "${sensors[@]}"
mc_payload_run approximate "$tangent" --payload slam-stabilized "${sensors[@]}"
mc_payload_run fixed-heading "$fixed" --payload slam-stabilized "${sensors[@]}"
mc_payload_run ideal-imu "$tangent" --payload slam-rigid "${sensors[@]}" --imu-profile imu-ideal
mc_payload_run custom-imu "$tangent" --payload slam-stabilized "${sensors[@]}" \
  --imu-profile docs/fixtures/vslam-fw-a5a/custom-imu.json --imu-seed 123
mc_payload_run custom-mount "$tangent" --payload docs/fixtures/vslam-fw-a4b/custom-payload.json "${sensors[@]}"
mc_payload_run inspect "$tangent" --payload slam-stabilized "${sensors[@]}" --dry-run

python3 -m webot_package.mission_runner \
  --mission docs/fixtures/vslam-mission-a4c/north-authority.mission.json \
  --profile docs/contracts/examples/fw-forward.profile.json --configuration fw-default \
  --payload slam-stabilized "${sensors[@]}" --mode fast --log "$out/fixed-wing.jsonl"
```

## Independent payload on ROS 2

Select `--ros-payload` with the native sensor configuration on either aircraft. Select `--ros-bag` to record the same converted messages. Use a fresh log and bag path and a ROS domain reserved for the run. Camera runs require rendering.

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
export PYTHONPATH="$PWD/src/webot_package:${PYTHONPATH:-}"
export ROS_DOMAIN_ID=81 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
out=$(mktemp -d)
python3 -m webot_package.mission_runner \
  --mission docs/fixtures/vslam-mission-a4c/north-authority.mission.json \
  --profile docs/contracts/examples/fw-forward.profile.json --configuration fw-default \
  --payload slam-stabilized --sensors slam-sensors-default --mode fast --render \
  --ros-payload --ros-bag "$out/payload-bag" --log "$out/flight.jsonl"
ros2 bag play "$out/payload-bag"
```

Use the same ROS flags with the physical multirotor example above. To inspect topic, frame and calibration provenance, add `--dry-run`. Optional `--estimator-enable-time` and `--evaluation-start` are planned boundaries stored in the manifest. Enable simulation time on consumers and use the recorded clock in playback. The [ROS contract](../contracts/slam-payload-ros-v1.md) documents topic ownership and range validity.
