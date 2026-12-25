# Repository-level launch infrastructure

## Layout

| Path | Role |
|---|---|
| `stacks/` | User-facing, single-command **integrated system** launchers |
| `stacks/legacy/` | Historical integrated entry points (retained, not preferred) |
| `components/` | Supporting / historical ROS 2 launch compositions at repo level |

**Package-owned** launch files remain inside ROS 2 packages
(`src/*/launch`, `src/ekf_monoslam_bringup/scripts`). Do not move those here.

## Integrated stacks

| Launcher | Configuration | Notes |
|---|---|---|
| `stacks/webots_quad_laser.sh` | TFA300-L + velocity-free + earth_aerial defaults | **Preferred operator entry** |
| `stacks/webots_quad_novelocity.sh` | Velocity-free sonar defaults | Wrapper around integrated |
| `stacks/webots_quad_integrated.sh` | Velocity-aided baseline (`mars.wbt` default) | **Canonical backend** |

Examples (from any working directory):

```bash
./launch/stacks/webots_quad_laser.sh
./launch/stacks/webots_quad_laser.sh --viewer plot2
./launch/stacks/webots_quad_integrated.sh --globalslam true
./launch/stacks/webots_quad_laser.sh \
  --control-plan "$PWD/config/missions/legacy/control_plan.txt"
```

Stacks resolve the repository root from their script location, export
`EKF_REPO_ROOT`, and create `artifacts/{experiments,datasets,runtime,tmp}`.

LocalSLAM stacks also call `tools/ensure_localslam_blas.sh` (default
`LSLAM_BLAS_BACKEND=auto`: prefer single-threaded OpenBLAS, else system/netlib).
See `docs/design/localslam-computational-performance.md`.

## Legacy stacks

| Launcher | Notes |
|---|---|
| `stacks/legacy/launch_a1.sh` | Thin wrapper to `webots_quad_integrated.sh` |
| `stacks/legacy/legacy_quad_slam.sh` | Historical gnome-terminal + `components/quad_slam.launch.py` |

Legacy launchers are preserved for reference. Prefer the stacks above for
current work. Runtime support for `legacy_quad_slam.sh` is not smoke-validated.

## Components

Historical repo-level `.launch.py` files (cwd-sensitive compositions, earlier
bringup helpers). Prefer `ekf_monoslam_bringup` + stack shells for integrated
experiments.

## Old → new names

| Former root path | Current path |
|---|---|
| `./launch4.sh` | `./launch/stacks/webots_quad_laser.sh` |
| `./launch3.sh` | `./launch/stacks/webots_quad_novelocity.sh` |
| `./launch2.sh` | `./launch/stacks/webots_quad_integrated.sh` |
| `./launch_a1.sh` | `./launch/stacks/legacy/launch_a1.sh` |
| `./launch.sh` | `./launch/stacks/legacy/legacy_quad_slam.sh` |
| `launch/*.launch.py` | `launch/components/*.launch.py` |

## Artifacts

Generated outputs belong under ignored `artifacts/` (see `artifacts/README.md`).
Experimental evidence belongs under ignored `docs/evidence/`.
