# LSLAM-PERF-I4c — Experimental F1 shared ORB integration and short operational verification

**Verdict: PASS / GO for focused final validation and subsequent production promotion review — NOT production promotion in this slice**
**Date:** 2026-12-25
**Baseline:** `fde7fde8615362c1cf50790115cb28bdbca9f34b` + accepted I3a working-tree changes
**Optimization class:** Controlled Class C — visual front-end policy change
**Production default:** F0 unchanged (`LSLAM_SHARED_ORB` unset)
**Experimental selector:** `LSLAM_SHARED_ORB=f1` → F1-T shared ORB2000 pool

---

## 1. Executive summary

Integrated an opt-in frame-local shared ORB feature pool into the LocalSLAM visual path. When undelayed initialization and matching both need image features, a single ORB2000 `detectAndCompute` feeds production SSC / `Remove_close_points` initialization and an F1-T per-octave matching down-select into the existing FLANN-LSH matcher.

| Primary metric (steady mapping) | F0 | F1-T (`LSLAM_SHARED_ORB=f1`) | Δ |
|---|---:|---:|---:|
| Combined init+match median | 9.62 ms | 7.01 ms | **−2.62 ms** |
| Total visual median | 11.06 ms | 8.34 ms | **−2.72 ms** |
| Active landmarks (median) | 101 | 101 | 0 |
| Accepted matches (median) | 52 | 50 | −2 |
| Tracking interrupt frames | 0 | 0 | 0 |

Isolated front-end bench on I3a C1 images: **7.91 → 5.62 ms (−2.29 ms)**, consistent with I4b’s ≈2.54 ms estimate.

**Selected policy: F1-T** (per-octave budget + boundary-response ties). Probe vs ORB1000 reference: overlap **1.000** (strict F1: **0.970**); down-select cost negligible.

F0 remains default. No FLANN replacement, no EKF math changes, no production promotion, no commit/push.

---

## 2. Initial repository and build status

| Item | Value |
|---|---|
| HEAD | `fde7fde8615362c1cf50790115cb28bdbca9f34b` |
| Working tree | I3a retained + I4c experimental shared-ORB path |
| OpenCV | 4.6.0 |
| Threads | `OPENCV_NUM_THREADS=1`, `OPENBLAS_NUM_THREADS=1` |
| BLAS | OpenBLAS 0.3.26 (`deps/openblas-pthread`), confirmed in smoke `proc_maps` / startup logs |
| Attitude | Quaternion production default; Euler preserved |
| CTest | **52/52 PASS** (includes `test_perf_i4c_shared_orb`) |
| Image corpus | I3a C1 `flight.jsonl.sensors` 400×240 BGRA |

---

## 3. F1 versus F1-T preliminary comparison

I3a C1 strided frames (n=39 with ORB features), `OPENCV_NUM_THREADS=1`:

| Variant | Mean match cands | Ref ORB1000 overlap | Exact desc agree (overlap) | Down-select med | FLANN med |
|---|---:|---:|---:|---:|---:|
| F1 strict | 1000.0 | 0.970 | 1.0 | 0.081 ms | 1.176 ms |
| **F1-T** | **1031.5** | **1.000** | **1.0** | 0.077 ms | 1.222 ms |
| ORB1000 ref | 1031.5 | 1.0 | 1.0 | — | — |

OpenCV ORB1000 frequently returns ≈1020–1050 keypoints; strict budgets drop the extras that I4b attributed to most missing associations. F1-T restores them via cut-response ties with no material latency cost.

Table: `tables/downselection_comparison.csv`.

---

## 4. Selected down-selection policy

**Selected: F1-T**, exposed as `LSLAM_SHARED_ORB=f1` (single experimental value; no dual permanent F1/F1-T switch).

Rationale: full ORB1000 keypoint retention on this corpus, trivial implementation (`select_match_indices_f1(..., keep_boundary_ties=true)`), no FLANN tax vs F2.

Per-octave budget (OpenCV 4.6 geometric series, nfeatures=1000, L=8, s=1.2):
`[217, 181, 151, 126, 105, 87, 73, 60]` (sum 1000; remainder on final octave).

---

## 5. Shared feature-pool implementation

`localslam::FrameOrbPool` (`ekf_visual_shared_orb.hpp`):

- `image_seq`, `valid`, `shared_extract`
- `keypoints` + aligned `descriptors` rows
- `match_indices` / `match_indices_ready`

Lifetime: begin of each `Visual_update_e` → cleared; filled lazily by `ensure_shared_orb2000` when undelayed init consumes the pool. No cross-frame reuse, no geometry cache, no generalized framework.

Descriptor correspondence for init uses `KeyPoint::class_id` as the stable pool row index through SSC / `Remove_close_points` (no float re-association).

---

## 6. Conditional extraction behavior

| Required processing | Extraction |
|---|---|
| Init (undelayed) + match | Shared ORB2000 once; match uses F1-T subset |
| Matching only | Existing ORB1000 `detectAndCompute` |
| Init only | Shared ORB2000 (or historical path if delayed) |
| Neither | No extraction |

Matching reuses the pool only when `shared_extract && image_seq` matches the current frame. Match-only frames do not pay ORB2000.

Short F1 smoke (steady): shared extract **869/1159 (75%)**; match-shared **869**; match-ORB1000 **290**.

---

## 7. Initialization integration

Undelayed range path (`Visual_init_feats_method == "undelayed_range"`):

1. Ensure shared ORB2000
2. Response sort (stable indices via `class_id`)
3. Production SSC(50, 0.6)
4. Production `Remove_close_points` (border + mapped-feature exclusion)
5. Descriptor rows copied from the pool (no second ORB `compute`)

Preserved: eligibility, horizontal-plane range init, Jacobians, covariance augmentation, landmark metadata.

---

## 8. Matching integration

When the shared pool is live: F1-T indices → candidate keypoints/descriptors → existing FLANN-LSH (`LshIndexParams(12,20,2)`), ratio 0.75, pixel innovation gate, RANSAC unchanged.

When pool not live: unchanged ORB1000 path.

Only intended policy difference: candidate set from shared ORB2000 + F1-T.

---

## 9. Descriptor indexing verification

Unit tests (`test_perf_i4c_shared_orb`):

- Pool row indices unique; Hamming distance 0 between selected init descriptors and pool rows
- Frame begin clears validity; new seq does not reuse prior descriptors
- Octave budget sums to 1000; empty/undersized octaves handled

Table: `tables/feature_pool_verification.csv`.

---

## 10. Same-frame newly initialized landmark handling

Execution order preserved: `delete → initialize → match → correct`.

Matching runs after map/covariance augmentation, so newly initialized landmarks remain visible to the existing match policy. Only image-dependent ORB data is shared; no pre-init geometry snapshot is reused for matching.

---

## 11. Delayed initialization compatibility

**Explicit limitation:** delayed init (`Visual_init_feats_method == "delayed"`) retains the historical independent ORB detect/SSC/compute path inside `Get_img_points_for_init_feats`. Shared-pool consumption is gated to `undelayed_range` only.

Production smoke / preferred stack uses undelayed range. Delayed semantics were not silently altered.

---

## 12. Representative landmark association comparison

Historical per-landmark descriptors from earlier images were not recovered as a durable fixture set.

Fallback evidence:

1. **Same-image self-descriptor FLANN probe** (I4b-style, F0 vs F1-T train pools): 39 frames, 3120/3120 query-level dual accepts; lost=0, extra=0 (`tables/association_comparison.csv`). Strong pool fidelity; **not** a substitute for tracking robustness.
2. **Live short smoke:** active map size identical (101); accepted matches 52→50; zero interrupt frames; RANSAC hyp median unchanged (1).

---

## 13. Isolated computational results

`tables/frontend_benchmarks.csv` (29 strided I3a images, warm-up + interleaved reps):

| Metric | F0 med | F1-T med | Δ |
|---|---:|---:|---:|
| Combined front-end | 7.913 | 5.623 | **−2.290** |
| ORB (init+match / shared) | 3.28+3.47 | 4.27 | — |
| FLANN | 1.128 | 1.126 | ≈0 |
| Match-only (ORB1000+FLANN) | 4.544 | 4.557 | ≈0 |

Retains a meaningful fraction of the I4b ≈2.54 ms isolated saving.

---

## 14. Short operational test configuration and duration

| Item | Value |
|---|---|
| Script | `scripts/smoke_quad_short.sh` |
| World / mission | `earth_aerial.wbt`, continuous oval, quad + rigid payload, 5 m/s tangent profile |
| Attitude | Quaternion |
| GlobalSLAM / Plot2 / SLAM control feedback | Disabled (viewer none; observer standard-images) |
| Threads | OpenBLAS×1, OpenCV×1 |
| Stop policy | ≥25 s established mapping (`n_feats≥50`) or 55 s wall |
| **Actual steady span** | F0 **29.3 s**, F1 **29.8 s** |
| Runs | F0 then F1 (fresh F0 comparator; not historical I2/I3a latency) |

Runtime artifacts: `artifacts/experiments/lslam-perf-i4c/{F0,F1}-QUAD/` (gitignored experiments tree).

---

## 15. Measured operational computational improvement

Steady frames with map (`n_feats≥50`, `accepted>0`):

| Metric | F0 | F1-T | Δ |
|---|---:|---:|---:|
| detect_init med | 3.53 | 4.46 | +0.93 (ORB2000 charged here) |
| detect_match med | 4.08 | 0.20 | −3.89 (down-select only when shared) |
| init_ms med | 3.86 | 4.86 | +1.00 |
| match_ms med | 6.10 | 2.15 | −3.95 |
| **combined init+match** | **9.62** | **7.01** | **−2.62** |
| **total visual** | **11.06** | **8.34** | **−2.72** |
| correct_ms med | 1.37 | 1.23 | −0.14 |

Shared ORB counted once (under detect_init). Do not compare init_ms alone.

Table: `tables/operational_stage_comparison.csv`.

---

## 16. Short operational robustness comparison

| Metric | F0 | F1-T |
|---|---:|---:|
| Steady frames | 1039 | 1159 |
| Steady span (s) | 29.3 | 29.8 |
| Active landmarks med | 101 | 101 |
| Accepted matches med | 52 | 50 |
| RANSAC hyps med | 1 | 1 |
| Interrupt frames | 0 | 0 |
| Short-segment RMSE XY (m) | 0.29 | 0.38 |
| Short-segment RMSE Z (m) | 19.15 | 18.53 |
| Short-segment RMSE 3D (m) | 19.15 | 18.54 |

Notes:

- Short-segment odom↔truth nearest matching; Z magnitude is dominated by climb / frame conventions — **not** comparable to full-oval I3a RMSE.
- XY within expected run-to-run live variability; no unexplained tracking collapse.
- Do not treat this as long-duration drift equivalence.

Table: `tables/operational_robustness_comparison.csv`.

---

## 17. Regression results

| Suite | Result |
|---|---|
| `test_perf_i4c_shared_orb` (10 tests) | PASS |
| Complete LocalSLAM CTest | **52/52 PASS** |
| F0 default without env | Confirmed (unit + smoke log `mode=f0`) |
| `LSLAM_SHARED_ORB=f1` | Startup log `f1(F1-T)`; smoke activated |
| Invalid selector | Throws `invalid_argument` |
| Quaternion default / Euler support | Unchanged |
| I3a quat-norm + prediction rollback | Intact (prior WT) |
| FLANN-LSH params | Unchanged |
| Profiling default | Disabled unless `LSLAM_VISUAL_PROFILE=1` |
| NAM / VMT / GlobalSLAM | Unchanged |

---

## 18. Exact files created or modified

**Created**

- `src/localslam/src/ekf_visual_shared_orb.hpp`
- `src/localslam/src/ekf_visual_shared_orb.cpp`
- `src/localslam/test/test_perf_i4c_shared_orb.cpp`
- `docs/evidence/lslam-perf-i4c/REPORT.md`
- `docs/evidence/lslam-perf-i4c/scripts/{f1_vs_f1t_probe.cpp,frontend_bench_f0_f1.cpp,association_probe.cpp,smoke_quad_short.sh}`
- `docs/evidence/lslam-perf-i4c/tables/*.csv`
- `docs/evidence/lslam-perf-i4c/logs/*`

**Modified**

- `src/localslam/CMakeLists.txt` — shared orb source + gtest target
- `src/localslam/src/ekf.hpp` — pool members + test helpers
- `src/localslam/src/ekf_visual_update.cpp` — begin frame pool
- `src/localslam/src/ekf_visual_aux_methods.cpp` — ensure/select/init F1 path
- `src/localslam/src/ekf_visual_match_feats.cpp` — shared match subset
- `src/localslam/src/localslam_component.cpp` — startup mode diagnostic
- `src/localslam/src/visual_profile.hpp` — optional shared/match path counters

Large runtime CSVs/bags under `artifacts/experiments/lslam-perf-i4c/`.

---

## 19. Remaining limitations

1. Delayed init does not consume the shared pool (explicit F0 path).
2. No durable cross-image landmark-descriptor fixture; association evidence is self-probe + short live smoke.
3. Short smoke ≠ full oval / multi-aircraft campaign; RMSE Z not diagnostic here.
4. F1-T match candidate count ≈ ORB1000 (~1026–1031), not a strict 1000.
5. OpenCV version-specific ORB overshoot/ties; F1-T is a lightweight accommodation, not bit-exact ORB internals emulation.
6. Shared extract frequency ~75% in short smoke (init velocity/range gates) vs ~99.9% both-path estimate on longer I3a C1.

---

## 20. GO / NO-GO recommendation for production validation

**GO** for focused final validation and a subsequent production-promotion review.

Conditions already met for that next step:

- Explicit opt-in; F0 default preserved
- Meaningful operational savings (~2.6–2.7 ms on primary timers)
- No material short-smoke tracking regression
- Full LocalSLAM regression green
- Implementation small and reversible

**Not authorized here:** promoting F1 to the production default, committing, or pushing.

Optional before promotion: longer matched oval (estimation RMSE parity), delayed-init audit if that mode remains in use, and ARM64 spot-check of F1-T counts.

---

## Final technical summary

| Metric | F0 | Experimental F1 (F1-T) |
|---|---|---|
| ORB calls when both paths active | 2 (ORB2000 detect + ORB1000 dac) | 1 (ORB2000 dac) |
| Matching candidate count (med) | 1027 | 1026 |
| Initialization candidate budget | SSC 50 | SSC 50 (from shared pool) |
| ORB med/p95 (isolated / ops detect) | 3.28+3.47 / init 3.53+match 4.08 | shared 4.27 / 4.46+0.20 |
| FLANN med/p95 (isolated) | 1.13 / 1.21 | 1.13 / 1.21 |
| Combined front-end med/p95 (isolated) | 7.91 / 8.38 | 5.62 / 5.86 |
| Combined init+match med/p95 (ops) | 9.62 / 11.90 | 7.01 / 8.30 |
| Total visual med/p95 (ops) | 11.06 / 13.92 | 8.34 / 10.03 |
| Active landmarks | 101 | 101 |
| Accepted observations | 52 | 50 |
| RANSAC hypotheses | 1 | 1 |
| Tracking interruptions | 0 | 0 |
| Short-segment estimation error | XY 0.29 / Z 19.2 | XY 0.38 / Z 18.5 |

1. **Policy:** F1-T — restores ORB1000 overshoot via boundary ties; selected over strict F1.
2. **Isolated savings:** −2.29 ms combined front-end.
3. **Operational savings:** −2.62 ms combined init+match; −2.72 ms total visual.
4. **Conditional extraction:** shared on ~75% of short-smoke steady frames; match-only keeps ORB1000.
5. **Behavior deltas:** Class-C candidate set; init SSC from shared detectAndCompute; match counts ≈F0.
6. **Descriptor indexing:** class_id-stable; unit-tested Hamming identity.
7. **Delayed init:** explicitly F0 path.
8. **Regression:** 52/52 PASS.
9. **Files:** listed in §18.
10. **Smoke duration:** ~29–30 s established mapping each.
11. **Blockers for promotion:** longer validation + product decision; none blocking experimental GO.
12. **Recommendation:** **GO** for subsequent production validation — **do not promote in I4c**.
