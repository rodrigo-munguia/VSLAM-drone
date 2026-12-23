# ADR — Standalone ROS Bag Replay for Production LocalSLAM / GlobalSLAM

**Status:** Accepted (architecture only; **REPLAY-A2**, 2026-12-04)  
**Project:** VSLAM-drone (`EKF-MonoSLAM-Range-To-Base`)  
**Predecessors:** REPLAY-A1 / A1b (evidence packs cited in timestamp ADR; not present in tree — reconciled in [REPLAY-A2 REPORT](../evidence/vslam_tools_replay_a2/REPORT.md)), LSLAM-TIME-D3, LSLAM-COMPUTE-A2, LSLAM-COMPUTE-B1  
**Implementation:** REPLAY-B1 (validate-only preflight) **done**; B2 playback + lifecycle deferred

## 1. Context

Production LocalSLAM now runs a **timestamp-driven** regular EKF cycle (`Prediction_model: noise_driven`), **latest-value** measurement ingress, logical time from the **ROS clock** (`use_sim_time` + `/clock` when simulating time), and standalone launch via `localslam.launch.py` (no Webots, control, or integrated bringup). GlobalSLAM has a matching standalone entry (`globalslam.launch.py`).

Independent datasets may originate from hardware, external simulators, other ROS 2 projects, or acquisition utilities. A **small orchestration tool** must wrap the **existing** estimators without forking estimation math or introducing a second offline implementation.

REPLAY-A1 identified risks of wall-clock coupling and ambiguous bag contracts under the **old** timing model. TIME-D1…D3 retired that model for UAV production. This ADR defines the **post-D3** replay architecture and points to the versioned external contract: [`docs/contracts/rosbag-dataset-contract.md`](../contracts/rosbag-dataset-contract.md).

## 2. Decision

### 2.1 Primary playback mechanism

Use standard **`ros2 bag play`** as the primary playback mechanism:

- Configurable **`--rate`**
- **`--clock`** (or equivalent) so nodes with `use_sim_time:=true` observe a coherent logical timeline
- Normal ROS topic delivery and **explicit topic remapping** into production subscriptions
- **Topic allowlist** — only operator-selected sensor (and optional calibration) streams are played

**Not accepted:**

- Estimator-specific playback-speed parameters inside LocalSLAM
- A separate offline estimator implementation
- Synchronous measurement acknowledgment between player and estimator
- A custom deterministic dataset delivery scheduler (lossless max-speed equivalence remains **deferred**, per timestamp ADR §10)

Slower playback is an operational mitigation for **computational** measurement losses (latest-value overwrites, visual latency). Verification uses existing time diagnostics (`time_diag` JSON) where enabled — not a new architecture.

### 2.2 Estimator remains source-agnostic

The production component consumes ROS messages on migrated subscriptions (`Sensor_input_mode: standard`). The replay tool **remaps** bag topics to the same names used by `localslam.launch.py` (e.g. `/EKFslam/image`). No changes to estimator internals are required for A2.

Acquisition timestamps for estimation come from message **`header.stamp`** (standard callbacks in `sensors_callbacks.cpp` / `sensor_conversions.cpp`). The worker’s **cycle end** follows **logical ROS time** when active ([`docs/contracts/localslam_timing.md`](../contracts/localslam_timing.md)). Bag playback must therefore publish `/clock` consistent with recorded message stamps when `use_sim_time` is true.

### 2.3 Tool ownership boundaries

| Owns replay tool | Does **not** own |
|------------------|------------------|
| Dataset preflight (`--validate-only`) | EKF algorithms, timing model, visual pipeline |
| ROS domain / process isolation policy | Webots, flight control, `quad_experiment.launch.py` |
| Launch orchestration (`localslam.launch.py`, optional `globalslam.launch.py`, optional Plot2) | Recorded mission commands, estimator outputs, control topics |
| Lifecycle: enable, visual activation, playback start/stop, failure cleanup | GlobalSLAM mapping algorithms |
| Topic allowlist + remapping config | Automatic multi-clock synchronization |

Planned code location: [`tools/rosbag_replay/`](../../tools/rosbag_replay/README.md) (Python orchestration + thin `replay.sh` entry point).

### 2.4 Configuration precedence

1. **Fatal:** Dataset contract version mismatch; preflight fatal errors.
2. **Replay operator YAML:** bag path, playback rate, domain id, topic map, profile id, output dirs.
3. **Existing estimator YAML** (referenced by path): tuning, `Speed_update`, `Visual_update`, `Altitude_input_mode`, `Calibration_source`, etc.
4. **Launch-time overrides** (replay tool): `use_sim_time`, remapped topic names, optional `calibration_source` / `camera_info_image_path` when manifest drives CameraInfo mode.

The replay config **must not** duplicate full estimator parameter sets.

## 3. Standalone launch pattern

**LocalSLAM:** `ros2 launch localslam localslam.launch.py` with `use_sim_time:=true` and launch args for topic remaps (`image_topic`, `imu_topic`, …).

**GlobalSLAM (optional):** `ros2 launch globalslam globalslam.launch.py` with `use_sim_time:=true`, default `Kf_topic` and `Estimator_reference_topic` wired to LocalSLAM outputs.

**Plot2 / RViz (optional):** Reuse existing `plot2` composable configuration pattern from `quad_experiment.launch.py` but **without** Webots or control nodes. A dedicated `tools/rosbag_replay/launch/replay_viz.launch.py` (B3) composes LocalSLAM + Plot2 in one container or sidecar — no Plot2 redesign.

## 4. Lifecycle (normative)

Default sequence for full replay (tool-enforced):

1. Set **`ROS_DOMAIN_ID`** (or equivalent isolation) per operator config.
2. Run **preflight**; abort on fatal errors.
3. Start estimator container(s) with `use_sim_time:=true`; wait for node visibility.
4. If `Calibration_source=camera_info`, wait until calibration latch or timeout (fatal).
5. Wait until ROS time is active when sim time is expected (`ros_time_is_active()` semantics).
6. Call **`/EKFslam/enable`** (`SetBool` true) when sensors will flow imminently (worker drops ingress until enabled).
7. Start **`ros2 bag play`** with allowlisted topics only (`--topics`) and `--clock`.
8. After prerequisites (attitude init path), trigger **visual activation** via existing `request_activate_visual_update()` path (`ekf_run_service` cmd `v` or enable hook — same as integrated missions).
9. If GlobalSLAM enabled: after valid **EstimatorReference** and KF traffic, call **`/gslam/enable`** true when operator opts into processing.
10. On playback end or operator interrupt: stop player, optional output capture, **`/EKFslam/enable`** false or process exit, teardown.

**Forbidden by default:**

- Replaying historical `/EKFslam/odometry`, `/gslam/*` outputs, flight-control topics, or recorded enable/reset commands.
- **Backward seek** or looped playback without full estimator **reset** and epoch boundary (timestamp-driven state is forward-only).

## 5. Isolation

- **ROS domain ID** is the primary isolation mechanism for replay vs live UAV or Webots on the same host.
- Do not launch `control`, `webot_package`, or `ekf_monoslam_bringup` integrated experiment for standalone replay.
- Ground truth topics, if present in the bag, are **never** subscribed by the estimator unless explicitly added in a future evaluation-only profile; they may be played into Plot2/RViz for comparison.

## 6. Determinism and equivalence

**Accepted now:** Paced replay at reduced `--rate` to limit latest-value drops and visual overload; validate with diagnostics.

**Deferred** (unchanged from timestamp ADR): bitwise or strict max-speed paced ≡ max-speed equivalence, custom ordered offline reader, full-system determinism with async GlobalSLAM feedback.

REPLAY-A1’s emphasis on a non–`ros2 bag` deterministic path remains a **future** option; it is **not** required for B1–B3.

## 7. GlobalSLAM notes

- Standalone GlobalSLAM is supported today; it consumes **keyframes** and **EstimatorReference** from LocalSLAM, not raw sensor replay.
- **`Mono_cam_*` in `globalslam_params.yaml` must match LocalSLAM intrinsics** when `Calibration_source: yaml`. CameraInfo-only LocalSLAM is **unsupported** for GlobalSLAM until calibration is transported on KF messages (documented in globalslam defaults).
- **`Slam_feedback`** / active pose writeback under timestamp-driven LocalSLAM has **not** been flight-validated (TIME-C3). Replay documentation must warn operators enabling feedback.
- **`Apply_global_corrections`** defaults false in standalone; correction gates remain operator/YAML controlled.

## 8. Dependencies for implementation

| Dependency | Notes |
|------------|--------|
| `rosbag2` CLI (`ros2 bag play`) | Required on replay host; **not** present on audited Jazzy install without `ros-$ROS_DISTRO-rosbag2` (see REPORT) |
| `localslam`, `globalslam`, `interfaces` packages | Built overlay `install/setup.bash` |
| `plot2` | Optional; same as integrated experiment |
| Python 3 + `pyyaml` | Preflight and orchestration |
| `ros2 launch`, `ros2 service` | Lifecycle |

## 9. Implementation slices (authorized next)

| Slice | Scope |
|-------|--------|
| **REPLAY-B1** | **Implemented:** `tools/rosbag_replay/` layout, YAML loader, **full-streaming** preflight, `--inspect`, JSON report ([`docs/evidence/vslam_tools_replay_b1/REPORT.md`](../evidence/vslam_tools_replay_b1/REPORT.md)) |
| **REPLAY-B1c** | **Implemented:** explicit `prepare_dataset.sh`, calibration manifest, extrinsic FLU→internal verification, validator extrinsic FATALs ([`docs/evidence/vslam_tools_replay_b1c/REPORT.md`](../evidence/vslam_tools_replay_b1c/REPORT.md)) |
| **REPLAY-B2** | Playback + lifecycle (blocked on argparse `--topics`; see B2 report) |
| **REPLAY-B2.1** | **Done:** Jazzy `--topics` last-wins fix; full `replay.sh` 1× PASS (~310.6 s). [`REPORT`](../evidence/vslam_tools_replay_b2_1/REPORT.md) |
| **REPLAY-B3** | Optional GlobalSLAM + Plot2/RViz thin launch; ground-truth viz optional |
| **REPLAY-B3a** | **Done:** `--viewer plot2` sidecar + eval Image/GT bridge. [`REPORT`](../evidence/vslam_tools_replay_b3a/REPORT.md). RViz and GlobalSLAM remain later. |
| **REPLAY-C1** | End-to-end validation on at least one recorded dataset |

## 10. Consequences

- External teams can build acquisition tools against **`vslam-dataset-contract/1.0.0`** without reading C++.
- Production estimator code stays unchanged until a future contract gap is proven.
- Operational replay quality depends on **timestamp quality**, **calibration consistency**, and **playback rate**, not on Webots timing.

## 11. Related documents

- [`docs/contracts/rosbag-dataset-contract.md`](../contracts/rosbag-dataset-contract.md)
- [`docs/contracts/localslam_timing.md`](../contracts/localslam_timing.md)
- [`docs/adr/localslam-timestamp-driven-estimator.md`](localslam-timestamp-driven-estimator.md)
- [`docs/evidence/vslam_tools_replay_a2/REPORT.md`](../evidence/vslam_tools_replay_a2/REPORT.md)