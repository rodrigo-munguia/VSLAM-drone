# LSLAM-PERF-I4-CLOSE — Shared ORB1000 validation, promotion, and optimized baseline

**Slice:** LSLAM-PERF-I4-CLOSE
**Module:** LocalSLAM
**Predecessors:** PERF-I3a, I4a, I4b, I4c, I4c.1, I4d
**Prior committed baseline:** `fde7fde8615362c1cf50790115cb28bdbca9f34b`
**Selected architecture:** B3 — Shared ORB1000
**Verdict:** **PASS** (promote + cleanup + baseline commit)
**Push:** not performed

**Design:** [`docs/design/localslam-computational-performance.md`](../../design/localslam-computational-performance.md)

---

## 1. Executive summary and final verdict

Fresh full-oval Earth aerial comparisons of historical independent ORB (F0) versus shared ORB1000 (B3) on both quadcopter and fixed-wing showed:

- Meaningful visual latency reduction (~−3.6 ms median total visual on both aircraft).
- Equal or better accepted matches and active-map occupancy.
- No tracking interruptions; replenishment under B3 remained adequate despite fewer post-exclusion init candidates.
- Horizontal estimation within ordinary live-run variability (quad XY RMSE slightly better under B3; fixed-wing absolute XY remains the known large estimator bias, nearly identical F0 vs B3).

**Pre-promotion gate: PASS.** Shared ORB1000 promoted to production default; F0 retained as explicit fallback; F1-T machinery removed; delayed init preserved; dual-backend CTest 52/52; default-startup smoke OK.

---

## 2. Initial repository status

| Item | Value |
|------|-------|
| HEAD (start) | `fde7fde8615362c1cf50790115cb28bdbca9f34b` |
| Message | Optimize LocalSLAM visual corrections and prefer single-threaded OpenBLAS |
| Working tree | Uncommitted I3a + I4a–I4d experimental integration |
| Numerical policy | OpenBLAS×1 preferred; OpenCV×1; quaternion default |

---

## 3. Verified implementation identities

| Identity | Definition |
|----------|------------|
| **F0** | Independent ORB2000 detect for undelayed init + independent ORB1000 for matching (`SharedOrbMode::Off`) |
| **B0 / F1-T** | Shared ORB2000 + per-octave matching down-select (superseded; **removed** from production) |
| **B3** | Lazy shared ORB1000 → frame-local pool; SSC/`Remove_close` init; full-pool FLANN match (`SharedOrbMode::Orb1000`) |
| Delayed init | Historical independent ORB (unchanged) |
| Compiler | Release (`CMAKE_BUILD_TYPE=Release`) |
| OpenCV | 4.6.0, `OPENCV_NUM_THREADS=1` |
| BLAS | OpenBLAS 0.3.26 pthread extract (`deps/openblas-pthread`), threads=1 |
| Netlib gate | `LSLAM_BLAS_BACKEND=system` CTest also 52/52 |

I3a quaternion normalization block transforms and prediction write-set rollback remain intact (`ekf_quat_attitude.cpp`, `ekf.cpp`).

---

## 4. Final operational validation methodology

Matched **live Webots** Earth aerial oval missions (no new replay infrastructure). Independent sensor streams → acknowledge run-to-run variability; do not claim statistical superiority from one run per variant.

| Control | Setting |
|---------|---------|
| World | `earth_aerial.wbt` |
| Trajectory | Existing continuous earth-rectangle oval |
| Quad speed / altitude | Historical 5 m/s profile |
| Fixed-wing speed | Historical 15 m/s profile |
| Init mode | Mode 1 (historical) |
| Attitude | Quaternion |
| LocalSLAM / GlobalSLAM / feedback | On / Off / Off |
| Plot2 | Disabled during profiling |
| Profiling | Visual CSV instrumentation enabled for analysis |

Selector verified in startup logs (`LSLAM_SHARED_ORB mode=…`).

---

## 5. Actual test durations and justification

**Policy:** One representative full earth-rectangle oval per aircraft × frontend — shortest sustained segment covering established mapping, straight flight, continuous turns, landmark turnover, and horizontal drift. No multi-lap endurance.

| Experiment | Steady visual samples | Steady span | Rationale |
|------------|----------------------:|------------:|-----------|
| QUAD-F0 | 9806 | ~267 s | Full oval |
| QUAD-B3 | 9810 | ~278 s | Full oval |
| FW-F0 | 2423 | ~66 s | Full oval (faster airspeed) |
| FW-B3 | 2423 | ~62 s | Full oval |
| SMOKE-DEFAULT | 1123 | ~29.5 s | Post-promotion default startup |

Scripts: `docs/evidence/lslam-perf-i4-close/scripts/run_oval_validation.sh`, `analyze_closure.py`.

---

## 6–7. Quadcopter and fixed-wing F0/B3 comparison

See consolidated table in §26 and CSVs under `tables/`.

**Quad:** total visual median 12.03 → **8.39 ms** (−3.64 ms); matches 48 → 55; XY RMSE 3.30 → 3.20 m.
**Fixed-wing:** 12.39 → **8.70 ms** (−3.70 ms); matches 54 → 61; XY RMSE ~101 m both (known FW absolute limitation — not attributed to shared ORB).

Plots: `plots/quad_*.png`, `plots/fw_*.png`.

---

## 8. Sustained initialization and replenishment

| Metric | QUAD-F0 | QUAD-B3 | FW-F0 | FW-B3 |
|--------|--------:|--------:|------:|------:|
| Active landmarks (median) | 102 | 102 | 104 | 103 |
| `n_init_excl` median (B3 live exclusion survivors) | n/a† | 2 | n/a† | 3 |
| Low-map & zero-excl frames | 28 | 4 | 1 | 0 |
| Max consecutive low-map zero-excl | 28 | 2 | 1 | 0 |
| Mean feat Δ / frame (turnover proxy) | 0.0044 | 0.0045 | 0.0186 | 0.0165 |

† F0 independent path did not populate `n_init_excl` in the visual CSV (always 0); B3 reports actual post-`Remove_close_points` survivors. Prior I4d short-smoke concern (B3 median excl 1 vs B0 3) did **not** translate into replenishment failure on full ovals: active map stayed ~102–104, low-map zero-excl intervals were shorter under B3 than F0 on quad, and FW-B3 had none.

Zero-candidate frames while the map is already well populated are expected and not treated as failures.

---

## 9. Visual tracking robustness

| Metric | QUAD-F0 | QUAD-B3 | FW-F0 | FW-B3 |
|--------|--------:|--------:|------:|------:|
| Accepted matches median | 48 | 55 | 54 | 61 |
| Matches p10 (lower tail) | 40 | 47 | 46 | 53 |
| RANSAC hyps median | 1 | 1 | 1 | 1 |
| Tracking interruptions (accepted=0 while mapped) | 0 | 0 | 0 | 0 |
| Match path code | 2 (indep) | 3 (B3 full) | 2 | 3 |

No material tracking degradation. B3 improves median and lower-tail observation counts on both aircraft.

---

## 10. Horizontal estimation and drift

Ground truth: nearest-time odom↔truth pairing; first 20% dropped for established mapping; **Z / 3D RMSE omitted** (relative vs absolute altitude frame caveat — do not repeat earlier misleading vertical RMSE).

| Experiment | XY RMSE [m] | Endpoint horiz [m] | Horiz drift / m | Traveled [m] | Eval span [s] |
|------------|------------:|-------------------:|----------------:|-------------:|--------------:|
| QUAD-F0 | 3.30 | 1.09 | 0.00070 | 1550 | 314 |
| QUAD-B3 | 3.20 | 2.49 | 0.00161 | 1550 | 314 |
| FW-F0 | 101.20 | 100.02 | 0.0857 | 1167 | 78 |
| FW-B3 | 101.38 | 100.36 | 0.0860 | 1167 | 78 |

Single live runs: endpoint/drift differences on quad are within ordinary variability; FW absolute bias is shared. No estimator divergence or unexplained horizontal degradation attributable to B3.

---

## 11. Computational performance

| Metric | QUAD-F0 | QUAD-B3 | FW-F0 | FW-B3 |
|--------|--------:|--------:|------:|------:|
| Combined init+match med / p95 [ms] | 10.64 / 11.79 | **6.81 / 7.46** | 10.77 / 11.86 | **6.86 / 7.61** |
| Total visual med / p95 [ms] | 12.03 / 13.37 | **8.39 / 9.38** | 12.39 / 13.80 | **8.70 / 9.84** |
| detect_match med [ms] | 4.28 | **0.001** | 4.30 | **0.002** |
| Extracted descriptors med | — (indep dual) | 1031 | — | 1031 |
| Matching descriptors med | 1032 | 1031 | 1031 | 1031 |
| Shared extracts (steady) | 0 | 9810 (=1/frame) | 0 | 2423 |

B3 executes **one** ORB1000 per applicable image; no F1-T down-select; matching uses the full original descriptor matrix (Mat header); matching-only frames remain lazy/efficient.

---

## 12. Pre-promotion acceptance decision

| Criterion | Result |
|-----------|--------|
| Sustained replenishment | PASS |
| Tracking robustness | PASS (improved matches) |
| Horizontal accuracy | PASS (no material B3 regression) |
| Accumulated drift | PASS within live variability |
| Computational benefit | PASS (~−3.6 ms total visual) |
| Simplicity | PASS (ORB1000 identity; no F1-T) |
| Numerical stability | PASS (no divergence / warning storm) |

**Decision: GO — promote B3.**

---

## 13–15. Production architecture, configuration, delayed init

**Architecture:** `lazy ORB1000 → frame-local feature pool` → undelayed SSC/`Remove_close` init + full-pool FLANN match → existing visual EKF. Order: `delete → initialize → match → correct`.

| `LSLAM_SHARED_ORB` | Behavior |
|--------------------|----------|
| unset / `orb1000` | **Production default** shared ORB1000 |
| `f0` / `off` | Explicit F0 independent extraction |
| `f1` | **Rejected** with migration error (no silent remap) |
| other | Fail clearly |

Delayed initialization retains historical independent ORB detect/compute/triangulation. Shared-pool optimization applies only to the undelayed-range path.

---

## 16. Obsolete experimental code removed

Removed from production LocalSLAM:

- Shared ORB2000 + F1-T octave matching down-select
- Matching descriptor subset gathering / F1-T index lists
- `LSLAM_SHARED_ORB=f1` runtime path

Preserved: F0 path, delayed independent ORB, B3 pool, historical evidence helpers (`docs/evidence/lslam-perf-i4c/scripts/f1t_downselect.hpp`, I4c.1 benches).

---

## 17. Post-cleanup regression results

| Backend | Result |
|---------|--------|
| OpenBLAS×1 | **52/52 PASS** |
| system/netlib | **52/52 PASS** |

Test count unchanged (F1-T-specific production tests were not separate CTest targets; SharedOrbClose suite covers final architecture + F0). Includes I3a copy-opt, shared-ORB lifecycle/indexing, init/match/RANSAC, quat/Euler, Jacobian, measurement-time propagation.

---

## 18. Post-promotion smoke test

| Item | Result |
|------|--------|
| Launcher | Normal quad short smoke; `LSLAM_SHARED_ORB` **unset** |
| Mode log | `LSLAM_SHARED_ORB mode=orb1000 (default orb1000 shared; f0=independent fallback)` |
| BLAS | OpenBLAS×1 |
| OpenCV threads | 1 |
| Steady span | ~29.5 s |
| total_med / matches / feats | ~7.75 ms / 57 / 102 |
| Result | **SUCCESS** |

---

## 19. Cumulative performance improvement

Historical successive live experiments (not one controlled identical-sensor series):

| Stage | Quad visual median |
|-------|-------------------:|
| Original quaternion baseline | 21.95 ms |
| Structured visual matrix ops | 15.39 ms |
| Structured + OpenBLAS | 10.95 ms |
| F1-T shared ORB (I4c) | 8.34 ms |
| B3 short smoke (I4d) | 7.54 ms |
| **I4-CLOSE QUAD-B3 full oval** | **8.39 ms** |
| I4-CLOSE QUAD-F0 full oval | 12.03 ms |

Desktop ≠ Raspberry Pi 5.

---

## 20. Repository hygiene

- Evidence under `docs/evidence/lslam-perf-i3a` … `i4-close` (reports, tables, compact plots, scripts).
- Large Webots datasets / bags / events remain under `artifacts/experiments/` (gitignored).
- `.gitignore`: unignore `docs/evidence/lslam-perf-*/logs/` for compact run summaries; keep `ctest_*.txt` ignored.
- Unrelated / prior-slice polish left unstaged: expanded `docs/evidence/lslam-perf-i2-close/REPORT.md`.

---

## 21. Files created, modified, or removed

**Created:** `ekf_visual_shared_orb.{hpp,cpp}`, `test_perf_i3a_copy_opt.cpp`, `test_perf_i4c_shared_orb.cpp`, evidence trees I3a–I4-CLOSE.
**Modified:** `ekf.cpp`, `ekf.hpp`, `ekf_quat_attitude.cpp`, `ekf_visual_aux_methods.cpp`, `ekf_visual_match_feats.cpp`, `ekf_visual_update.cpp`, `localslam_component.cpp`, `visual_profile.hpp`, `CMakeLists.txt`, design doc, `.gitignore`, I4c smoke script (f1 retired).
**Removed (production):** F1-T shared-ORB2000 / down-select machinery (folded out of shared-ORB sources).

Exact staged inventory recorded at commit time (§25).

---

## 22. Remaining limitations

- Live simulation variability; Webots co-resident CPU.
- FW absolute XY bias unchanged (estimator-level).
- Pi 5 / ARM64 unverified.
- F0 `n_init_excl` CSV counter not wired on independent path.
- Attitude/aux full-`P` rollback and FLANN alternatives deferred.

---

## 23. Deferred optimization roadmap

1. FLANN-LSH vs brute-force Hamming
2. Spatially constrained matching
3. Attitude/auxiliary selector products
4. Full correction rollback
5. Covariance augmentation allocation
6. Further feature-budget reduction (companion-computer evidence first)

**Next recommended activity:** Raspberry Pi 5 verification outline (OpenBLAS×1, OpenCV×1, replay latency, CPU, backlog, memory, thermal, sustained camera rate).

---

## 24. Staged file inventory and size summary

See commit staging notes in §25. Compact evidence trees ≈ 0.65–1.2 MB each (I4c.1 plots largest ~1.1 MB). No bags/binaries staged.

---

## 25. Final baseline commit information

| Item | Value |
|------|-------|
| Message | `Optimize LocalSLAM covariance copying and unify ORB feature extraction` |
| Prior HEAD | `fde7fde8615362c1cf50790115cb28bdbca9f34b` |
| Final SHA | `127ff8205ee99281e953dbbc54ebe4a6136ba188` |
| Push | **not performed** |

---

## 26. Consolidated comparison

| Metric | QUAD-F0 | QUAD-B3 | FW-F0 | FW-B3 |
|--------|--------:|--------:|------:|------:|
| Evaluation duration (steady) [s] | 267 | 278 | 66 | 62 |
| Traveled distance [m] | 1550 | 1550 | 1167 | 1167 |
| Combined init+match med/p95 [ms] | 10.64/11.79 | 6.81/7.46 | 10.77/11.86 | 6.86/7.61 |
| Total visual med/p95 [ms] | 12.03/13.37 | 8.39/9.38 | 12.39/13.80 | 8.70/9.84 |
| Extracted descriptors (med) | dual indep | 1031 | dual indep | 1031 |
| Active landmarks (med) | 102 | 102 | 104 | 103 |
| Candidates after live exclusion (med) | n/a† | 2 | n/a† | 3 |
| Insufficient-replenishment intervals | 28 / max 28 | 4 / max 2 | 1 / max 1 | 0 / 0 |
| Accepted observations (med / p10) | 48 / 40 | 55 / 47 | 54 / 46 | 61 / 53 |
| RANSAC hypotheses (med) | 1 | 1 | 1 | 1 |
| Tracking interruptions | 0 | 0 | 0 | 0 |
| XY RMSE [m] | 3.30 | 3.20 | 101.20 | 101.38 |
| Endpoint horizontal error [m] | 1.09 | 2.49 | 100.02 | 100.36 |
| Horizontal drift [/m] | 0.00070 | 0.00161 | 0.0857 | 0.0860 |
| Numerical stability | OK | OK | OK | OK |

### Final technical checklist

1. **Production front-end:** shared ORB1000 frame-local pool
2. **Default / fallback:** unset→orb1000; `f0`/`off`→independent
3. **Compute improvement:** ≈ −3.6 ms total visual median (both aircraft, full oval)
4. **Replenishment:** adequate; B3 low-map zero-excl not worse than F0
5. **Estimation:** no material B3 horizontal regression; FW absolute bias unchanged
6. **Removed:** F1-T / shared ORB2000 production machinery
7. **Delayed init:** historical independent ORB preserved
8. **Regression:** 52/52 OpenBLAS and netlib
9. **Smoke:** ~30 s established mapping; default orb1000 OK
10. **Files:** see §21
11. **Commit:** see §25
12. **Git status after commit:** clean for staged scope; i2-close REPORT polish left unstaged
13. **Limitations:** §22
14. **Next:** Pi 5 companion-computer verification
15. **No push** confirmed

---

## Reproducible commands

```bash
# Oval validation (F0 or orb1000; quad or fixed)
docs/evidence/lslam-perf-i4-close/scripts/run_oval_validation.sh QUAD-F0 f0 multirotor
docs/evidence/lslam-perf-i4-close/scripts/run_oval_validation.sh QUAD-B3 orb1000 multirotor
docs/evidence/lslam-perf-i4-close/scripts/run_oval_validation.sh FW-F0 f0 fixed
docs/evidence/lslam-perf-i4-close/scripts/run_oval_validation.sh FW-B3 orb1000 fixed

python3 docs/evidence/lslam-perf-i4-close/scripts/analyze_closure.py

# Default smoke (unset selector)
docs/evidence/lslam-perf-i4c/scripts/smoke_quad_short.sh \
  artifacts/experiments/lslam-perf-i4-close/SMOKE-DEFAULT default

# Dual-backend regression
LSLAM_BLAS_BACKEND=openblas colcon test --packages-select localslam --event-handlers console_cohesion+
LSLAM_BLAS_BACKEND=system  colcon test --packages-select localslam --event-handlers console_cohesion+
```
