# Documentation index

| Document | Role |
|---|---|
| [`../README.md`](../README.md) | **Start here** — build, launch, operator controls |
| [`contracts/localslam_timing.md`](contracts/localslam_timing.md) | Production LocalSLAM timestamp-driven EKF cycle |
| [`design/localslam-quaternion-attitude.md`](design/localslam-quaternion-attitude.md) | LocalSLAM attitude representation (quaternion default; Euler supported) |
| [`design/localslam-computational-performance.md`](design/localslam-computational-performance.md) | LocalSLAM Class-A visual optimizations + preferred single-threaded OpenBLAS |
| [`evidence/lslam-quat-close/REPORT.md`](evidence/lslam-quat-close/REPORT.md) | Quaternion series closure / baseline commit evidence |
| [`evidence/lslam-perf-i2-close/REPORT.md`](evidence/lslam-perf-i2-close/REPORT.md) | Computational performance series closure / optimized baseline commit |
| [NAM-DESIGN-001](design/navigation-aided-mapper.md) | Navigation-Aided Mapper living technical design (v0.48) under [ADR-ATP-001](adr/aerial-target-perception.md) |
| [VMT-DESIGN-001](design/visual-marker-tracking.md) | Visual Marker Tracking living technical design (v3.3; formerly ARUCO-DESIGN-001); package `vmt`; related [ADR-ATP-001](adr/aerial-target-perception.md); independent of NAM/LS/GS |
| [`guides/vmt-usage.md`](guides/vmt-usage.md) | VMT operator guide: build, ROS interfaces, parameters, oval benchmark, start/stop action |
| [`milestones/vmt-m1.md`](milestones/vmt-m1.md) | VMT-M1 milestone: accepted scope, simulation results, limitations |
| [`fixtures/`](fixtures/) | Tracked mission / profile / payload JSON retained for tests and operator guides |
| [`evidence/`](evidence/) | Local-only experimental evidence (gitignored): `nam-*`, `vslam-*` slice trees (reports, plots, recordings) |
| [`../artifacts/`](../artifacts/) | Local-only generated workspaces (gitignored): experiments, datasets, runtime, tmp |
| [`adr/localslam-timestamp-driven-estimator.md`](adr/localslam-timestamp-driven-estimator.md) | Timing architecture ADR |
| [`adr/localslam-three-mode-initialization.md`](adr/localslam-three-mode-initialization.md) | Three-mode init / C1 nav convention (Proposed, A1b) |
| [`evidence/vslam_ls_init_a1b/REPORT.md`](evidence/vslam_ls_init_a1b/REPORT.md) | LS-INIT-A1b — C1 / unified Mode 1–2 (authoritative) |
| [`evidence/vslam_ls_init_a1c/REPORT.md`](evidence/vslam_ls_init_a1c/REPORT.md) | LS-INIT-A1c — independent yaw measurement noise |
| [`evidence/vslam_ls_init_a2/REPORT.md`](evidence/vslam_ls_init_a2/REPORT.md) | LS-INIT-A2 — Mode 1 historical orientation / C1 |
| [`evidence/vslam_ls_init_a1/REPORT.md`](evidence/vslam_ls_init_a1/REPORT.md) | LS-INIT-A1 baseline investigation (partially superseded) |
| [`history/`](history/) | Slice-era contracts and bring-up notes (A2–A9, G1) |
| [`history/G1_globalslam_interface_contract.md`](history/G1_globalslam_interface_contract.md) | Global SLAM audit + G2–G5 close-out (identity, viz, correction path) |
| [`evidence/`](evidence/) | Retained smoke/CSV artifacts from pre-consolidation runs |

## Artifact and evidence locations

- Keep the **repository root** for maintained project structure and standard
  development infrastructure (`src/`, `config/`, `tools/`, `docs/`, colcon
  `build/` / `install/` / `log/`, tracked launch scripts and control plans).
- Put **experimental evidence** (slice reports, plots, recordings) under
  gitignored `docs/evidence/`.
- Put **generated experiment workspaces**, datasets, runtime CSVs/logs and
  temporary files under gitignored `artifacts/` (`experiments/`, `datasets/`,
  `runtime/`, `tmp/`). See [`artifacts/README.md`](../artifacts/README.md).
- Do **not** create new arbitrary root-level experiment directories (for example
  `exp_*` or `.fw-*-data`). Prefer `artifacts/experiments/<run>/`.
- Keep reusable scripts, source, configuration and essential fixtures in
  tracked locations (`docs/fixtures/` for mission/profile JSON used by tests).
- Explicit user-provided output paths outside these trees remain supported.

Authoritative experiment parameters live in repository `config/` and are
installed by `ekf_monoslam_bringup`. After editing `config/` or
`config/missions/legacy/control_plan.txt`, rebuild/reinstall that package so the share tree updates.

Supported quadrotor LocalSLAM profiles: `config/quad_params.yaml`
(`./launch/stacks/webots_quad_integrated.sh`, velocity-aided) and `config/quad_params_no_velocity.yaml`
(`./launch/stacks/webots_quad_novelocity.sh`, T2-optimized velocity-free). Evidence:
[`evidence/lslam_nov_vel_t2/`](evidence/lslam_nov_vel_t2/).

Historical notes in `history/` may still mention `install_a1` overlays and
the removed OpenCV `plot` package; prefer the root README for current
commands. GT / EstimatorReference contract updates are recorded in
`history/A9_integrated_launch_plot2.md` (superseding the old first-odometry
/ empty-Path epoch description).
