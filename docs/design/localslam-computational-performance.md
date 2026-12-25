# LocalSLAM computational performance

**Status:** Closed through **PERF-I4-CLOSE** (shared ORB1000 production).
**Evidence:** [`lslam-perf-i2-close`](../evidence/lslam-perf-i2-close/REPORT.md) … [`lslam-perf-i4-close`](../evidence/lslam-perf-i4-close/REPORT.md).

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
`src/localslam/launch/blas_env.py`. Selection runs **before** the component
container starts.

Do **not** change system-wide `update-alternatives`. Do **not** enable
multithreaded BLAS based on CPU count.

## Accepted estimator optimizations

| Slice | Change |
|-------|--------|
| I1a | Block-structured single-observation RANSAC hypothesis products |
| I1b | Structured batch visual correction (Option B: explicit `A = H P`) |
| I2 | Prefer single-threaded OpenBLAS (no equation changes) |
| I3a | Quaternion normalization block transforms; prediction write-set rollback |
| **I4-CLOSE** | **Shared ORB1000** frame-local pool (Class C visual front-end) |

Instrumentation (`LSLAM_VISUAL_PROFILE`, `LSLAM_STAGE_PROFILE`) remains **off** by default.

## Production visual front-end (I4-CLOSE)

| Mode | `LSLAM_SHARED_ORB` | Behavior |
|------|---------------------|----------|
| **Shared ORB1000 (default)** | unset / `orb1000` | Lazy ORB1000 → frame-local pool → SSC/`Remove_close` init + full-pool FLANN match |
| F0 fallback | `f0` / `off` | Historical independent ORB2000 init detect + ORB1000 match |
| Retired | `f1` | Rejected with migration error (F1-T experiment removed) |

### Architecture

1. Invalidate frame-local pool at the start of each `Visual_update_e`.
2. Lazy `ORB(1000).detectAndCompute` on first undelayed-init or match consumer.
3. Undelayed-range init: response sort → SSC(50, 0.6) → border → live `Remove_close_points` using stable pool row indices (`KeyPoint::class_id`).
4. Matching: complete original descriptor matrix (Mat header view) → existing FLANN-LSH.
5. Order preserved: `delete → initialize → match → correct`.
6. Delayed initialization retains historical independent ORB (not shared-pool).

OpenCV may return slightly more than 1000 keypoints (response-tie overshoot); all returned keypoints are retained.

## Cumulative operational results (historical successive experiments)

Live Earth oval series; **not** a single identical-sensor controlled benchmark.

| Development stage | Quadcopter visual median |
|-------------------|-------------------------:|
| Original quaternion baseline | 21.95 ms |
| Structured visual matrix operations | 15.39 ms |
| Structured + OpenBLAS | 10.95 ms |
| F1-T shared ORB (I4c experimental) | 8.34 ms |
| B3 shared ORB1000 (I4d short smoke) | 7.54 ms |
| **I4-CLOSE QUAD-B3 full oval** | **8.39 ms** |
| I4-CLOSE QUAD-F0 full oval (fresh comparator) | 12.03 ms |

Fresh I4-CLOSE F0-versus-B3 comparison (full earth-rectangle oval, OpenBLAS×1):

| Aircraft | F0 total med | B3 total med | Δ |
|----------|-------------:|-------------:|--:|
| Quadcopter | 12.03 ms | 8.39 ms | −3.64 ms |
| Fixed-wing | 12.39 ms | 8.70 ms | −3.70 ms |

See `docs/evidence/lslam-perf-i4-close/REPORT.md`.

### Qualifications

- Live simulation variability; independent LocalSLAM process CPU not fully isolated from Webots.
- Raspberry Pi 5 / ARM64 performance **unmeasured**.
- Fixed-wing absolute XY error remains a known estimator limitation (nearly identical F0 vs B3).
- Single-threaded numerical execution remains the deployment policy.

## Install (preferred)

```bash
sudo apt-get install -y libopenblas0-pthread
# or repo-local: ./tools/setup_localslam_openblas.sh
```

## Launch

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export EKF_REPO_ROOT="$PWD"
./launch/stacks/webots_quad_laser.sh …
```

## Remaining optimization roadmap (deferred)

1. FLANN-LSH versus brute-force Hamming matching.
2. Optional spatially constrained descriptor matching.
3. Attitude / auxiliary measurement selector products.
4. Full correction rollback optimization (full-`P` attitude/aux updates).
5. Covariance augmentation allocation hygiene.
6. Further feature-budget reduction (only with companion-computer evidence).

**Next:** Raspberry Pi 5 verification — OpenBLAS×1, OpenCV×1, sensor replay latency, CPU, backlog, memory, thermal, sustained camera rate. Do not claim Pi performance from desktop measurements.
