# LocalSLAM computational performance

**Status:** Closed (PERF-A1 → I1a → I1b → I1c → I2 → **I2-CLOSE**).  
**Evidence:** [`lslam-perf-a1`](../evidence/lslam-perf-a1/REPORT.md) … [`lslam-perf-i2`](../evidence/lslam-perf-i2/REPORT.md), [`lslam-perf-i2-close`](../evidence/lslam-perf-i2-close/REPORT.md).

## Production numerical backend

| Item | Policy |
|------|--------|
| Preferred BLAS/LAPACK | **OpenBLAS** (pthread build) when available |
| Numerical threads | **1** (`OPENBLAS_NUM_THREADS=GOTO_NUM_THREADS=OMP_NUM_THREADS=1`) |
| Fallback | System/netlib with an explicit startup message (`auto`) |
| Mandatory dependency | **No** — Armadillo still links SONAME `libblas`/`liblapack` |
| Attitude default | Quaternion (Euler supported) |

### Selection (`LSLAM_BLAS_BACKEND`)

| Value | Behavior |
|-------|----------|
| `auto` (default) | Prefer OpenBLAS; if missing → system + warning |
| `openblas` | Require OpenBLAS; fail clearly if missing |
| `system` | Force system BLAS/LAPACK (typically netlib) |

Implemented by `tools/ensure_localslam_blas.sh` (integrated stacks) and
`src/localslam/launch/blas_env.py` (`ros2 launch localslam …`). Selection runs
**before** the component container process starts. LocalSLAM logs the effective
backend once at init (`blas_runtime_report`).

Discovery order (OpenBLAS): `LSLAM_OPENBLAS_LIBDIR` →
`/usr/lib/<triplet>/openblas-pthread` (apt) → `$EKF_REPO_ROOT/deps/openblas-pthread`
→ user-local paths → `pkg-config`.

Do **not** change system-wide `update-alternatives`. Do **not** enable
multithreaded BLAS based on CPU count.

## Accepted estimator optimizations (Class A)

| Slice | Change |
|-------|--------|
| I1a | Block-structured single-observation RANSAC hypothesis products |
| I1b | Structured batch visual correction (Option B: explicit `A = H P`) |
| I2 | Prefer single-threaded OpenBLAS (no equation changes) |

Instrumentation (`LSLAM_VISUAL_PROFILE`, `LSLAM_STAGE_PROFILE`) remains **off** by default.

## Cumulative operational results (live Earth oval)

Matched live experiments (I1c V0/V2 + I2 B0/B1). Not identical-sensor replay.

| Metric | Original baseline (V0/netlib) | Structured + OpenBLAS |
|--------|-----------------------------:|----------------------:|
| Quadcopter visual median | 21.95 ms | 10.95 ms |
| Fixed-wing visual median | 23.80 ms | 11.67 ms |
| Quadcopter visual correction median | 11.76 ms | 1.15 ms |
| Fixed-wing visual correction median | 13.29 ms | 1.34 ms |

### Qualifications

- Live simulation variability; independent LocalSLAM process CPU not fully isolated from Webots.
- Raspberry Pi 5 / ARM64 performance **unmeasured** in this series.
- OpenBLAS benefit depends on hardware and workload.
- Single-threaded numerical execution remains the deployment policy.

## Install (preferred)

```bash
# Debian/Ubuntu x86_64 or arm64 (does not switch system alternatives by itself)
sudo apt-get install -y libopenblas0-pthread
# optional headers if building other tools against OpenBLAS
# sudo apt-get install -y libopenblas-pthread-dev
```

Without sudo, a repo-local extract is supported (gitignored):

```bash
./tools/setup_localslam_openblas.sh   # -> deps/openblas-pthread
```

Verify:

```bash
export EKF_REPO_ROOT="$PWD"
./tools/verify_localslam_blas.sh auto
./tools/verify_localslam_blas.sh system
LSLAM_BLAS_BACKEND=openblas ./tools/verify_localslam_blas.sh openblas
```

## Launch

Integrated stacks source `ensure_localslam_blas` automatically
(`launch/stacks/webots_quad_integrated.sh` and wrappers).

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export EKF_REPO_ROOT="$PWD"   # enables deps/openblas-pthread discovery
./launch/stacks/webots_quad_laser.sh …
```

Standalone:

```bash
ros2 launch localslam localslam.launch.py blas_backend:=auto
# or: blas_backend:=system | blas_backend:=openblas
```

Externally managed `component_container` processes must inherit the configured
environment **before** start (source `tools/ensure_localslam_blas.sh` in that shell).

## Remaining optimization roadmap

1. Prediction / attitude rollback block backups and auxiliary selectors (Class A).  
2. Optional further residual batch structure (diminishing returns under OpenBLAS).  
3. ORB detect/match reuse remains Class C (policy-bound).  
4. On-device Raspberry Pi 5 verification of OpenBLAS×1.
