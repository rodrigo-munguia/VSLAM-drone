# Standalone rosbag replay tool

**Status:** REPLAY-B3a — inspect, validate-only, prepare, automated replay, optional **`--viewer plot2`**. Headless default: `--viewer none`.

**Full replay:**

```bash
./tools/rosbag_replay/replay.sh \
  --bag /path/to/prepared/bag \
  --config tools/rosbag_replay/config/uav_accelerator_b1c_prepared.yaml \
  --rate 1.0 \
  --output-dir /path/to/results
```

Jazzy `ros2 bag play --topics` must be a **single** flag followed by all names (`--topics a b c`). Repeating `--topics` keeps only the last topic.

**Plot2 (optional, operator display):**

```bash
./tools/rosbag_replay/replay.sh \
  --bag /home/rmung/DEV/projects/uav_accelerator/runtime/slam_runs/reference/b1-20261202-160304/prepared_b1c/bag \
  --config tools/rosbag_replay/config/uav_accelerator_b1c_prepared.yaml \
  --rate 1.0 \
  --viewer plot2 \
  --output-dir /tmp/vslam_replay_plot2
```

Requires a working display (`DISPLAY`). After bag playback ends, Plot2 stays open until you close the window or press **Ctrl+C**. That stops Plot2, LocalSLAM, the recorder, and the bag player (if still running). Do not use `--viewer rviz2` (not implemented).

Independent orchestration around production LocalSLAM / GlobalSLAM. Contract: [`docs/contracts/rosbag-dataset-contract.md`](../../docs/contracts/rosbag-dataset-contract.md).

## Prerequisites

- ROS 2 **Jazzy** (`source /opt/ros/jazzy/setup.bash`)
- Python 3, **PyYAML** (system `python3-yaml` on Ubuntu)
- **`rosbag2_py`** and storage plugins (not installed by default on minimal Jazzy images)

Install (requires sudo once):

```bash
./tools/rosbag_replay/install_deps.sh
# or:
sudo apt-get install ros-jazzy-rosbag2 ros-jazzy-rosbag2-py \
  ros-jazzy-rosbag2-storage-mcap ros-jazzy-rosbag2-storage-sqlite3 \
  ros-jazzy-rosbag2-storage-default-plugins
```

Message packages used by the validator: `sensor_msgs`, `mavros_msgs`, `geometry_msgs`, `nav_msgs` (from desktop/ros base).

## Layout

```
tools/rosbag_replay/
  replay.sh              # CLI wrapper
  install_deps.sh
  config/                # operator YAML examples
  vslam_replay/          # Python package
  tests/                 # pytest (synthetic bags)
```

## Usage

**Inspect** bag metadata (no `rosbag2_py` required):

```bash
./tools/rosbag_replay/replay.sh \
  --bag /path/to/bag_directory \
  --inspect
```

**Full preflight validation** (requires `rosbag2_py`; scans every message on selected topics):

```bash
./tools/rosbag_replay/replay.sh \
  --bag /path/to/bag_directory \
  --config tools/rosbag_replay/config/uav_accelerator_b1.yaml \
  --validate-only \
  --output-dir /path/to/replay_out
```

Exit codes: `0` = validation pass, `1` = validation fail (FATAL findings), `2` = usage, `3` = internal error.

Writes `validation_report.json` and optional `effective_localslam_params.yaml` under `--output-dir` (never into the bag directory).

## Configuration

Two layers (see A2 ADR):

1. **Replay YAML** — profile, bag path (or `--bag` override), topic map, references to estimator YAML.
2. **Estimator YAML** — mathematical tuning (`config/quad_params_*.yaml`); not duplicated in replay config.

Overrides without editing estimator files:

```yaml
estimator:
  localslam_params: config/quad_params_no_velocity_tfa300l.yaml
  calibration_source: camera_info   # yaml | camera_info
  camera_info_image_path: raw       # raw | rectified
  altitude_input_mode: derived_altitude  # or fluid_pressure
```

Optional **parameter overlay** (merged at preflight into `effective_localslam_params.yaml`; does not modify source YAML):

```yaml
estimator:
  localslam_params: config/uav_localslam_no_velocity.yaml
  localslam_params_overlay: tools/rosbag_replay/config/overlays/uav_accelerator_localslam.yaml
```

Native UAV Accelerator full-flight profile: `config/uav_accelerator.yaml` (production base + overlay above). Paths resolve relative to the replay config directory or repository root.

Streams must map **explicit** bag topic names per role (`monocular_camera`, `imu_attitude`, …).

**Calibration manifest** (required for camera replay with `calibration_source: camera_info`):

```yaml
calibration_manifest: calibration/uav_b1_camera2_manifest.yaml
```

Verified `Mono_cam_2_robot_*` extrinsics — never silently inherit Webots YAML defaults.

**Prepared dataset flag** (after explicit preparation):

```yaml
dataset:
  prepared: true
```

## Dataset preparation (raw → playback timeline)

Separate from validate/play. Never overwrites the source bag.

```bash
./tools/rosbag_replay/prepare_dataset.sh \
  --bag /path/to/original/bag \
  --config tools/rosbag_replay/config/uav_accelerator_b1c.yaml \
  --output-bag /path/to/prepared/bag
```

Policy: `prepared_storage_timestamp = header.stamp` (acquisition ns), global sort by acquisition time with documented tie-breaks; `/tf_static` latched at the first measurement timestamp. Writes `preparation_report.json` beside the output bag.

Ordinary `replay.sh --validate-only` does **not** prepare or repair bags.

## Severity

| Level | Effect |
|-------|--------|
| FATAL | Validation fails (exit 1) |
| WARNING | Pass with documented limitation |
| INFO | Informational |

No `--force` bypass for FATAL.

## Tests

```bash
source /opt/ros/jazzy/setup.bash
cd tools/rosbag_replay
pytest -q
```

Skipped automatically if `rosbag2_py` is missing.

## Programmatic API

```python
from vslam_replay.config_loader import load_replay_config
from vslam_replay.validator import validate_dataset

cfg = load_replay_config(Path("config/uav_accelerator_b1.yaml"), bag_override="/path/to/bag")
result = validate_dataset("/path/to/bag", cfg, output_dir=Path("/tmp/out"))
```

## Not in B1c

- `ros2 bag play`, estimator launch, Plot2/RViz (REPLAY-B2+).