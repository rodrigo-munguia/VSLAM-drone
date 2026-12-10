# Documentation index

| Document | Role |
|---|---|
| [`../README.md`](../README.md) | **Start here** — build, launch, operator controls |
| [`localslam_timing.md`](localslam_timing.md) | Production LocalSLAM timestamp-driven EKF cycle |
| [`adr/localslam-timestamp-driven-estimator.md`](adr/localslam-timestamp-driven-estimator.md) | Timing architecture ADR |
| [`adr/localslam-three-mode-initialization.md`](adr/localslam-three-mode-initialization.md) | Three-mode init / C1 nav convention (Proposed, A1b) |
| [`evidence/vslam_ls_init_a1b/REPORT.md`](evidence/vslam_ls_init_a1b/REPORT.md) | LS-INIT-A1b — C1 / unified Mode 1–2 (authoritative) |
| [`evidence/vslam_ls_init_a1c/REPORT.md`](evidence/vslam_ls_init_a1c/REPORT.md) | LS-INIT-A1c — independent yaw measurement noise |
| [`evidence/vslam_ls_init_a2/REPORT.md`](evidence/vslam_ls_init_a2/REPORT.md) | LS-INIT-A2 — Mode 1 historical orientation / C1 |
| [`evidence/vslam_ls_init_a1/REPORT.md`](evidence/vslam_ls_init_a1/REPORT.md) | LS-INIT-A1 baseline investigation (partially superseded) |
| [`history/`](history/) | Slice-era contracts and bring-up notes (A2–A9, G1) |
| [`history/G1_globalslam_interface_contract.md`](history/G1_globalslam_interface_contract.md) | Global SLAM audit + G2–G5 close-out (identity, viz, correction path) |
| [`evidence/`](evidence/) | Retained smoke/CSV artifacts from pre-consolidation runs |

Authoritative experiment parameters live in repository `config/` and are
installed by `ekf_monoslam_bringup`. After editing `config/` or
`control_plan.txt`, rebuild/reinstall that package so the share tree updates.

Supported quadrotor LocalSLAM profiles: `config/quad_params.yaml`
(`./launch2.sh`, velocity-aided) and `config/quad_params_no_velocity.yaml`
(`./launch3.sh`, T2-optimized velocity-free). Evidence:
[`evidence/lslam_nov_vel_t2/`](evidence/lslam_nov_vel_t2/).

Historical notes in `history/` may still mention `install_a1` overlays and
the removed OpenCV `plot` package; prefer the root README for current
commands. GT / EstimatorReference contract updates are recorded in
`history/A9_integrated_launch_plot2.md` (superseding the old first-odometry
/ empty-Path epoch description).
