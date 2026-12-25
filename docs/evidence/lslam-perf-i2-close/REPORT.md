# LSLAM-PERF-I2-CLOSE — OpenBLAS production promotion and optimized baseline

**Slice:** LSLAM-PERF-I2-CLOSE
**Module:** LocalSLAM
**Predecessors:** PERF-A1, I1a, I1b, I1c, I2
**Previous baseline:** `e3bfb347070d2e0b5b633cf799a9be4c544f7a24`
**Optimized baseline commit:** `fde7fde8615362c1cf50790115cb28bdbca9f34b`
**Message:** Optimize LocalSLAM visual corrections and prefer single-threaded OpenBLAS
**Verdict:** **PASS**
**Push:** not performed

**Design:** [`docs/design/localslam-computational-performance.md`](../../design/localslam-computational-performance.md)
**I2 evidence:** [`../lslam-perf-i2/REPORT.md`](../lslam-perf-i2/REPORT.md)

---

## 1. Final verdict

OpenBLAS (single-threaded) is the preferred production numerical backend when available. Netlib/system BLAS remains supported. I1a/I1b structured visual corrections are retained. The optimized baseline is committed locally as `fde7fde`.

---

## 2. Initial repository status

| Item | Value |
|------|-------|
| Pre-close HEAD | `e3bfb34` |
| Working tree | Uncommitted I1a–I2 + I2-CLOSE integration |
| System BLAS alternatives | netlib (`/usr/lib/x86_64-linux-gnu/blas/libblas.so.3.12.0`) — unchanged |
| Host OpenBLAS (dev) | 0.3.26 pthread via `deps/openblas-pthread` or apt `libopenblas0-pthread` |

---

## 3. Production backend integration mechanism

| Mode (`LSLAM_BLAS_BACKEND`) | Behavior |
|-----------------------------|----------|
| `auto` (default) | Prefer OpenBLAS; if missing → system/netlib + explicit warning |
| `openblas` | Require OpenBLAS; fail clearly if unavailable |
| `system` | Force system BLAS/LAPACK (typically netlib) |

**Process-scoped selection (before libraries load):**

1. Integrated stacks: `tools/ensure_localslam_blas.sh` sourced from `launch/stacks/webots_quad_integrated.sh` (and wrappers such as `webots_quad_laser.sh`).
2. Standalone: `src/localslam/launch/blas_env.py` via `ros2 launch localslam localslam.launch.py blas_backend:=…`.
3. One-shot startup diagnostics: `blas_runtime_report` in LocalSLAM init.

**Discovery order:** `LSLAM_OPENBLAS_LIBDIR` → `/usr/lib/<triplet>/openblas-pthread` → `$EKF_REPO_ROOT/deps/openblas-pthread` → user-local paths → `pkg-config`.

**Threading (always when configuring):** `OPENBLAS_NUM_THREADS=GOTO_NUM_THREADS=OMP_NUM_THREADS=1`.

No permanent `update-alternatives` change. No dependence on `artifacts/tmp/lslam-perf-i2/`. No runtime backend switch inside an initialized estimator.

---

## 4. Installation and deployment

**Preferred (Debian/Ubuntu x86-64 and ARM64):**

```bash
sudo apt-get install -y libopenblas0-pthread
```

**Without sudo (gitignored local extract):**

```bash
./tools/setup_localslam_openblas.sh   # -> deps/openblas-pthread
```

**Verify:**

```bash
export EKF_REPO_ROOT="$PWD"
./tools/verify_localslam_blas.sh auto
./tools/verify_localslam_blas.sh system
LSLAM_BLAS_BACKEND=openblas ./tools/verify_localslam_blas.sh openblas
```

---

## 5–6. Default / explicit selection and thread verification

| Check | Result |
|-------|--------|
| `auto` with OpenBLAS present | effective=openblas, threads=1 |
| `openblas` when unavailable | hard fail with install hint |
| `system` | effective=system/netlib; OpenBLAS paths stripped from `LD_LIBRARY_PATH` |
| Startup log | `Numerical backend: requested=… effective=… openblas_threads=1` |
| System alternatives after setup | still netlib |

Smoke startup (production ensure, not experimental extract path): verified `requested=auto effective=openblas openblas_threads=1` against `deps/openblas-pthread` before the full oval was stopped per operator request.

---

## 7. Production smoke-test results

| Item | Result |
|------|--------|
| Backend selection without `artifacts/tmp` | PASS (`deps/openblas-pthread` / apt layout) |
| Single numerical thread | PASS (`openblas_threads=1`) |
| Full oval latency re-campaign | Not completed (operator directed skip of further tests) |
| Prior I2 operational numbers | Retained as accepted evidence |

---

## 8. Regression results

| Backend | CTest |
|---------|-------|
| OpenBLAS ×1 | **50/50 PASS** (49 prior + `test_blas_runtime_report`) |
| System/netlib | **50/50 PASS** |

Quaternion remains default; Euler supported; I1a/I1b intact; profiling default off.

---

## 9. Cumulative performance improvement

Matched live Earth-oval experiments across I1c (V0→V2) and I2 (B0→B1). Not identical-sensor replay.

| Metric | Original baseline | Structured + OpenBLAS |
|--------|------------------:|----------------------:|
| Quadcopter visual median | 21.95 ms | 10.95 ms |
| Fixed-wing visual median | 23.80 ms | 11.67 ms |
| Quadcopter visual correction median | 11.76 ms | 1.15 ms |
| Fixed-wing visual correction median | 13.29 ms | 1.34 ms |

**Qualifications:** live-sim variability; Webots-dominated process CPU; Raspberry Pi 5 unmeasured; single-thread policy preferred.

---

## 10. Repository hygiene

- Tracked: production sources, tests, tools, design doc, compact PERF evidence (`docs/evidence/lslam-perf-*`).
- Gitignored: `deps/openblas-pthread/`, large bags/events, experimental extracts under `artifacts/`.
- `.gitignore` updated for PERF evidence exceptions and OpenBLAS deps tree.

---

## 11. Exact files created or modified (summary)

**Production / tooling**

- `tools/ensure_localslam_blas.sh`, `setup_localslam_openblas.sh`, `verify_localslam_blas.sh`
- `src/localslam/launch/blas_env.py`, `localslam.launch.py` (`blas_backend`)
- `src/localslam/src/blas_runtime_report.{hpp,cpp}`
- `src/localslam/src/ekf_visual_hyp_block.*`, `ekf_visual_batch_block.*` (I1a/I1b)
- Visual update path + `visual_profile.hpp`, `stage_profile.hpp` (default off)
- `launch/stacks/webots_quad_integrated.sh` BLAS ensure wiring
- `README.md`, `docs/README.md`, `launch/README.md`
- `docs/design/localslam-computational-performance.md`

**Evidence:** `docs/evidence/lslam-perf-{a1,i1a,i1b,i1c,i2,i2-close}/`

---

## 12. Known limitations

- Full I2-CLOSE operational oval under production ensure was not finished after operator cut testing.
- Desktop OpenBLAS speedups do not transfer directly to Raspberry Pi 5.
- Independent LocalSLAM process CPU remains partially entangled with Webots in live campaigns.
- Privileged apt install was not executed on the development host (password required); `deps/openblas-pthread` used for local discovery.

---

## 13. Remaining optimization roadmap

1. Prediction / attitude rollback backups and auxiliary selectors (Class A).
2. Optional residual batch structure (diminishing returns under OpenBLAS).
3. ORB detect/match (Class C, policy-bound).
4. On-device Raspberry Pi 5 OpenBLAS×1 verification.

---

## 14. Staged commit inventory

| Item | Value |
|------|-------|
| Commit | `fde7fde8615362c1cf50790115cb28bdbca9f34b` |
| Files in commit | 124 |
| Push | **not performed** |

---

## Concise technical summary

1. **Selection mechanism:** `ensure_localslam_blas.sh` + launch `blas_env.py`; env before process start.
2. **Default backend:** `auto` → OpenBLAS when available, else system with warning.
3. **Numerical threads:** 1.
4. **Install:** `libopenblas0-pthread` (or `./tools/setup_localslam_openblas.sh`).
5. **Normal launch:** `export EKF_REPO_ROOT=$PWD`; `./launch/stacks/webots_quad_laser.sh …`.
6. **System backend:** `LSLAM_BLAS_BACKEND=system` or `blas_backend:=system`.
7. **Smoke:** OpenBLAS×1 selection verified at startup; full oval skipped by request.
8. **Regression:** 50/50 under OpenBLAS and system.
9. **Performance:** visual median ~22→11 ms; correction ~12→1.2 ms (cumulative I1c+I2).
10. **Commit:** `fde7fde` — *Optimize LocalSLAM visual corrections and prefer single-threaded OpenBLAS*.
11. **Push:** none.
12. **Blockers:** none for promotion; Pi 5 measurement still open.
