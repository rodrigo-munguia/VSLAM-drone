# VSLAM-drone

C++ ROS 2 research / simulation stack for monocular EKF-SLAM on UAVs, with
range-aided landmark initialization and Webots bring-up.

**License:** [MIT](LICENSE)

![](figures/webots_earth_aerial_slam.jpg)

*Webots `earth_aerial` flight with Plot2: downward camera features, estimated
vs ground-truth pose, and local map / path.*

## References

1. R. Munguia, J. C. Trujillo, A. Grau,  
   **UAV navigation using EKF-MonoSLAM aided by range-to-base measurements**,  
   *Drones* 9 (8), 570, 2025.  
   https://doi.org/10.3390/drones9080570

2. R. Munguia, A. Grau, Y. Bolea, G. Obregón-Pulido,  
   **A simultaneous control, localization, and mapping system for UAVs in GPS-denied environments**,  
   *Drones* 9 (1), 69, 2025.  
   https://doi.org/10.3390/drones9010069

3. R. Munguia, J. C. Trujillo, E. Guerra, A. Grau,  
   **A hybrid visual-based SLAM architecture: Local filter-based SLAM with keyframe-based global mapping**,  
   *Sensors* 22 (1), 210, 2022.  
   https://doi.org/10.3390/s22010210

## Tested environment

| Item | Version |
|---|---|
| OS | Ubuntu 24.04 |
| ROS 2 | Jazzy |
| Webots | R2025a |
| Default launcher | `./launch/stacks/webots_quad_laser.sh` |
| Default world | `earth_aerial.wbt` |
| Default viewer | Plot2 (ImGui / GLFW) |
| Optional viewer | RViz2 |

## Components

**Composable nodes (app container):** Local SLAM (`EKFslam`), Webots bridge
(`WEBOTb`), Control (`ControlQuad`), optional Plot2.

**Separate processes:** Webots (`webot_package`), operator keyboard, optional
RViz2.

**Also in-tree (not required for the default experiment):** Global SLAM,
dataset playback, and the two independent perception modules below.

| Module | Role |
|---|---|
| Local SLAM | Estimates the vehicle pose and a local map from camera and aiding sensors |
| Global SLAM | Optional keyframe-based global map on top of Local SLAM |
| NAM (`src/nam/`) | Maps the scene using external navigation ([design](docs/design/navigation-aided-mapper.md)) |
| VMT (`src/vmt/`) | Tracks ArUco markers using external navigation ([guide](docs/guides/vmt-usage.md)) |

VMT does not depend on Local SLAM, Global SLAM or NAM. To run its Webots benchmark:
`./launch/stacks/webots_vmt_benchmark.sh`.

## Dependencies

**Required for the integrated experiment**

- ROS 2 Jazzy + `webots_ros2`  
  `sudo apt-get install ros-jazzy-webots-ros2`
- Webots R2025a (`WEBOTS_HOME`, typically `/usr/local/webots`)
- Armadillo + BLAS/LAPACK (SONAME `libblas` / `liblapack`)
- OpenCV (contrib as needed by Local/Global SLAM)
- GTSAM 4.2.x only if building `globalslam` (see `tools/gtsam_prefix.env.example`)

**Preferred numerical backend (LocalSLAM)**

- OpenBLAS, **single-threaded**, when available  
  `sudo apt-get install -y libopenblas0-pthread`  
  (x86-64 and ARM64; does not require changing system-wide BLAS alternatives)
- Without sudo: `./tools/setup_localslam_openblas.sh` → gitignored `deps/openblas-pthread`
- Selection: `LSLAM_BLAS_BACKEND=auto|openblas|system` (default `auto`)  
  See [`docs/design/localslam-computational-performance.md`](docs/design/localslam-computational-performance.md)
- Netlib/system BLAS remains supported (`LSLAM_BLAS_BACKEND=system`)
- Verify: `./tools/verify_localslam_blas.sh auto`

**Optional**

- `libglfw3-dev` — required to build Plot2
- `ros-jazzy-rviz2` — only for `--viewer rviz2`

## Installation / build

```bash
cd ~/DEV/projects/VSLAM-drone
source /opt/ros/jazzy/setup.bash
sudo apt-get install -y libglfw3-dev ros-jazzy-webots-ros2
# Preferred LocalSLAM BLAS (optional but recommended):
sudo apt-get install -y libopenblas0-pthread

colcon build \
  --packages-select interfaces localslam webotbridge control \
    ekf_monoslam_bringup webot_package plot2 keyboard \
  --build-base build --install-base install

source install/setup.bash
```

Standalone Local SLAM only:

```bash
colcon build --packages-select interfaces localslam \
  --build-base build --install-base install
```

Global SLAM (optional; needs GTSAM on `CMAKE_PREFIX_PATH`):

```bash
# set -a && source tools/gtsam_prefix.env && set +a
colcon build --packages-select interfaces globalslam \
  --build-base build --install-base install
```

Override the install prefix with `EKF_INSTALL_BASE` if needed (default:
`install/`).

## Run the simulation (preferred: webots_quad_laser)

**Default production path** is laser-assisted, velocity-free LocalSLAM
(TFA300-L profile) in the Earth-like world:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export EKF_REPO_ROOT="$PWD"   # OpenBLAS discovery (apt path or deps/openblas-pthread)

./launch/stacks/webots_quad_laser.sh --control-plan "$PWD/config/missions/legacy/control_plan.txt"
```

LocalSLAM stacks call `tools/ensure_localslam_blas.sh` before starting ROS
components (single-threaded OpenBLAS when present). Force system/netlib with
`LSLAM_BLAS_BACKEND=system`. Standalone:
`ros2 launch localslam localslam.launch.py blas_backend:=auto`.

`launch/stacks/webots_quad_laser.sh` defaults:

| Setting | Default |
|---|---|
| World | `earth_aerial.wbt` |
| Params | `config/quad_params_no_velocity_tfa300l.yaml` |
| Range | `tfa300l` (`/laser_range`) |
| Auto-start plan | **off** — start from EKF-Operator |
| LocalSLAM timing | Timestamp-driven regular EKF cycle, **33 Hz** max (`Pred_dt_max` 0.05 s) |
| LocalSLAM attitude | **Quaternion** default (`Attitude_representation`); Euler remains selectable |

Equivalent explicit form:

```bash
./launch/stacks/webots_quad_laser.sh \
  --world earth_aerial.wbt \
  --control-plan "$PWD/config/missions/legacy/control_plan.txt"
```

Useful options (forwarded through `launch/stacks/webots_quad_integrated.sh`):

```bash
./launch/stacks/webots_quad_laser.sh --viewer plot2          # default Plot2
./launch/stacks/webots_quad_laser.sh --viewer rviz2
./launch/stacks/webots_quad_laser.sh --viewer none
./launch/stacks/webots_quad_laser.sh --slam-feedback false   # GT GPS control feedback (YAML default)
./launch/stacks/webots_quad_laser.sh --auto-start-plan true  # start mission without pressing 'a'
./launch/stacks/webots_quad_laser.sh --globalslam true       # optional Global SLAM
```

### Flight / trajectory velocity limits

Unified trajectory + tracker saturations (R5a production defaults). Override
from any integrated stack launcher:

| Flag | Default | Meaning |
|---|---:|---|
| `--traj-v-max-xy` | 3.0 m/s | Planned path speed limit (horizontal) |
| `--traj-v-max-z` | 1.5 m/s | Planned path speed limit (vertical) |
| `--traj-v-max` | 3.0 m/s | Legacy isotropic traj vmax (prefer xy/z) |
| `--traj-a-max` | 0.8 m/s² | Trajectory acceleration limit |
| `--traj-j-max` | 2.0 m/s³ | Trajectory jerk limit |
| `--tracker-v-max-xy` | 3.5 m/s | Tracker horizontal velocity setpoint sat |
| `--tracker-v-max-z` | 1.5 m/s | Tracker vertical velocity setpoint sat |

Example (slower cruise):

```bash
./launch/stacks/webots_quad_laser.sh --control-plan "$PWD/config/missions/legacy/control_plan.txt" \
  --traj-v-max-xy 1.5 --tracker-v-max-xy 2.0
```

There is no separate CLI flag to toggle LocalSLAM `Speed_update` (body-velocity
EKF aiding). That is selected by the launcher YAML profile
(`webots_quad_laser` / `webots_quad_novelocity` = velocity-free;
`webots_quad_integrated` = velocity-aided).

### Other launchers

| Launcher | Default YAML | Range | Notes |
|---|---|---|---|
| **`./launch/stacks/webots_quad_laser.sh`** | `quad_params_no_velocity_tfa300l.yaml` | TFA300-L | **Preferred** — laser + velocity-free + `earth_aerial` |
| `./launch/stacks/webots_quad_novelocity.sh` | `quad_params_no_velocity.yaml` | Sonar | Velocity-free, sonar |
| `./launch/stacks/webots_quad_integrated.sh` | `quad_params.yaml` | Sonar | Velocity-aided baseline; default world `mars.wbt` |

```bash
./launch/stacks/webots_quad_novelocity.sh                         # sonar + velocity-free
./launch/stacks/webots_quad_integrated.sh                         # sonar + velocity-aided
./launch/stacks/webots_quad_integrated.sh --world earth_aerial.wbt
```

Starts **one** Webots, **one** application container, **one** viewer (or
none), plus an **EKF-Operator** terminal. Status/logs stay in the launching
terminal. Ctrl-C cleans up launcher-owned processes.

Viewer notes: [`docs/viewers.md`](docs/viewers.md).

## Operator controls

In the **EKF-Operator** terminal (plan does **not** auto-start by default):

| Key | Action |
|---|---|
| `a` | **Start / stop the control plan** (`config/missions/legacy/control_plan.txt`) |
| `s` | Enable / disable Local SLAM (`/EKFslam/enable`; visual on start) |
| `w` | Coordinated reset (`/EKFslam/reset` + control; clear Plot2 if present) |
| `t` | Takeoff / land |
| `q` | Quit operator |
| flight keys | `r/f/d/g` translate, `i/k` up/down, `j/l` yaw, space stop |

Plot2-only keys (`-/+`, `1`–`3`, pan `4/5/6/8`, `7` clear, `9` screenshot) are
active only when `--viewer plot2`.

## Configuration

| Source | Role |
|---|---|
| `config/quad_params_no_velocity_tfa300l.yaml` | **Default** for `webots_quad_laser` |
| `config/quad_params.yaml` | Velocity-aided sonar baseline (`webots_quad_integrated`) |
| `config/quad_params_no_velocity.yaml` | Velocity-free sonar (`webots_quad_novelocity`) |
| `config/missions/legacy/control_plan.txt` | Default mission plan |
| `config/mobile_params.yaml`, `omni_params.yaml` | Alternate platforms |

After editing `config/` or control plans under `config/missions/legacy/`, rebuild/reinstall
`ekf_monoslam_bringup` so the installed share tree updates when you rely on
installed defaults. Absolute `--params-file` / `--control-plan` paths load
source files directly.

### LocalSLAM range acceptance (summary)

| Parameter | Sonar default | Laser (`webots_quad_laser`) |
|---|---:|---:|
| `Range_assoc_min_m` | 0.4 | 0.1 |
| `Range_assoc_max_m` | 6.0 | 150.0 |
| `Range_init_min_m` | 0.5 | 0.5 |
| `Range_allow_altitude_fallback` | true | false |

See [`docs/evidence/lslam_range_b4/`](docs/evidence/lslam_range_b4/).

## Standalone Local SLAM

```bash
source install/setup.bash
ros2 launch localslam localslam.launch.py
```

Remap standard inputs (`~/image`, `~/imu`, `~/odometry`, …) as in
`docs/history/A7_localslam_standalone.md`.

## Interfaces (summary)

**Standard (preferred):** `nav_msgs/Odometry` `/odometry`, `nav_msgs/Path`
`/EKFslam/path`, `sensor_msgs/PointCloud2` `/EKFslam/landmarks`, plus remapped
`sensor_msgs` / `mavros_msgs` sensor inputs.

**Custom retained:** `interfaces/Frame`, `interfaces/Lslam`, range-to-base and
related experiment messages; `interfaces/EstimatorReference` (latched Local
SLAM reference epoch for GT adapters).

**Ground truth:** `nav_msgs/Path` `/ground_truth/path` (RViz2) and
`geometry_msgs/PointStamped` `GT_topic` (Plot2).

## Repository layout

```
config/                 system YAML + missions/legacy/ control plans
launch/stacks/          integrated stack entry points (preferred: webots_quad_laser.sh)
launch/components/      historical repo-level ROS launch compositions
src/                    ROS packages + shared common/
docs/                   index, contracts, design, guides, milestones, history/, evidence/
tools/                  smoke/, audit/, analysis/, rosbag_replay/
artifacts/              ignored experiment/runtime outputs
figures/                graphics used by this README
LICENSE                 MIT
build/ install/ log/    conventional colcon trees (gitignored)
```

## LocalSLAM timing (production)

UAV `noise_driven` estimation uses a **timestamp-driven regular EKF
cycle**: logical ROS time, latest-value-per-modality measurements, at most
one correction per modality per cycle, then physical prediction to the
cycle end. Hardware, Webots, and standard `ros2 bag play` share this
mechanism. Wall-clock noise-driven prediction is retired.

See [`docs/adr/localslam-timestamp-driven-estimator.md`](docs/adr/localslam-timestamp-driven-estimator.md)
and [`docs/contracts/localslam_timing.md`](docs/contracts/localslam_timing.md).

**Next phase (not implemented here):** a standalone `ros2 bag play` replay
tool (preflight, topic remap, calibration check, managed lifecycle,
optional GlobalSLAM, Plot2/RViz). Deterministic lossless offline processing
remains deferred.

## Known limitations

- Operational smoke checks are **not** accuracy or paper-parity claims.
- Plot2 latest-estimate vs latest-GT error remains approximate.
- FluidPressure altitude support is deferred (derived GPS-height default).
- Optional Global SLAM needs GTSAM 4.2.x; see
  [`docs/history/G1_globalslam_interface_contract.md`](docs/history/G1_globalslam_interface_contract.md).
- Active LocalSLAM pose writeback from GlobalSLAM (`Slam_feedback`) was **not**
  exercised under the timestamp-driven cycle (TIME-C3 used publish-only GS).

More detail: [`docs/README.md`](docs/README.md).
