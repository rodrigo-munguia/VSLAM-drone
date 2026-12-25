# LSLAM-PERF-I4d — Simplified shared ORB1000 integration and operational verification

**Verdict: PASS / GO for I4-CLOSE (prefer B3 as production shared architecture) — NOT production promotion in this slice**
**Date:** 2026-12-25
**Baseline:** `fde7fde` + I3a + experimental I4c
**Selected architecture:** B3 — `LSLAM_SHARED_ORB=orb1000`
**Production default:** F0 unchanged
**B0 reference:** `LSLAM_SHARED_ORB=f1` preserved

---

## 1. Executive summary

Integrated B3 into LocalSLAM as an explicit experimental mode. A single lazy ORB1000 `detectAndCompute` fills a frame-local pool used by undelayed-range SSC/`Remove_close_points` initialization and by matching via the **complete** descriptor matrix (no F1-T down-select, no full-pool gather).

| Metric (steady mapping) | B0 F1-T | B3 orb1000 | Δ |
|---|---:|---:|---:|
| Combined init+match median | 7.37 ms | 5.93 ms | **−1.44 ms** |
| Total visual median | 8.91 ms | 7.54 ms | **−1.37 ms** |
| Total visual p95 | 10.34 ms | 9.06 ms | −1.28 ms |
| ORB extract count (med) | 2047 | 1026 | −1021 |
| Match candidates (med) | 1026 | 1026 | 0 |
| Match prep (`detect_match`) med | 0.20 ms | **0.002 ms** | F1-T eliminated |
| Active landmarks med | 103 | 101 | −2 |
| Accepted matches med | 52 | **56** | +4 |
| Tracking interrupts | 0 | 0 | 0 |
| Short-segment XY RMSE | 0.33 m | **0.22 m** | run-to-run |

CTest **52/52 PASS**. F0 default and B0 F1-T retained. No promote / commit / push.

---

## 2. Initial repository and build status

| Item | Value |
|---|---|
| HEAD | `fde7fde8615362c1cf50790115cb28bdbca9f34b` |
| OpenCV | 4.6.0 |
| Threads | OpenCV=1, OpenBLAS=1 (confirmed in smoke) |
| Build | Release, `colcon build --packages-select localslam` |
| CTest | **52/52** including `PerfI4dOrb1000.*` |
| B0 identity | Unchanged F1-T ORB2000 + `select_match_indices_f1t` |

---

## 3. B3 implementation architecture

```
begin_visual_frame_orb_pool  → invalidate pool
undelayed init (if eligible) → ensure_shared_orb_pool(nfeat=1000) → SSC / Remove_close (class_id rows)
match                        → ensure_shared_orb_pool (lazy) → keypoints + Mat header view → FLANN
```

- `SharedOrbMode::Orb1000` (`LSLAM_SHARED_ORB=orb1000`)
- Matching uses `CandidateDescriptors = frame_orb_pool_.descriptors` (header-only; no subset gather)
- Matching does **not** call F1-T
- Original ORB keypoint/descriptor order preserved; init sorts a **copy** with `class_id`

---

## 4. Experimental activation

| Selector | Mode |
|---|---|
| unset / `f0` / `off` | F0 |
| `f1` | B0 F1-T |
| `orb1000` (also `b3`) | B3 |
| other | `invalid_argument` (fatal at startup) |

Startup log: `LSLAM_SHARED_ORB mode=orb1000(B3) ...`

---

## 5. Frame-local extraction and lifetime

- Pool cleared each `Visual_update_e`
- Lazy extract on first consumer (init or match)
- B3: one ORB1000 whether init+match, match-only, or init-only
- No cross-frame reuse
- Delayed init: still historical independent ORB (undelayed gate unchanged)

Smoke B3: `shared_orb_extract` on all steady frames; `match_orb_path=3` (B3 full pool) exclusively.

---

## 6. Initialization integration

Undelayed-range only. Production SSC(50,0.6), border, live `Remove_close_points` against **predicted** mapped features. Descriptors copied by stable pool row index. Shared descriptor matrix not reordered.

---

## 7. Matching integration

Complete pool → existing FLANN-LSH, ratio 0.75, innovation gate, RANSAC. Train indices index pool rows directly. B0 path untouched.

---

## 8. Descriptor indexing and ordering verification

Unit tests (`test_perf_i4c_shared_orb.cpp`):

- `B3PoolMatchesIndependentOrb1000` — exact keypoint fields + Hamming 0 vs standalone ORB1000
- `B3InitDoesNotMutateMatchingPoolOrder` — pool order/descriptors unchanged after init select
- `B3DoesNotBuildF1TMatchIndices` — no F1-T index list

Table: `tables/feature_pool_verification.csv`.

---

## 9. Delayed initialization compatibility

Shared-pool init remains gated to `Visual_init_feats_method == "undelayed_range"`. Delayed path unchanged.

---

## 10. Focused computational benchmarks

Isolated (I4c.1 corpus, B0 vs B3): combined front-end **5.19 → 4.35 ms (−0.84)**.

Operational (this slice):

| Metric | B0 | B3 |
|---|---:|---:|
| Combined init+match med/p95 | 7.37 / 8.57 | **5.93 / 7.12** |
| Total visual med/p95 | 8.91 / 10.34 | **7.54 / 9.06** |
| detect_init med | ~4.8 | ~3.6 |
| detect_match med | 0.20 | **0.002** |

Table: `tables/frontend_benchmarks.csv`, `tables/operational_stage_comparison.csv`.

---

## 11. Short operational test configuration and duration

| Item | Value |
|---|---|
| Harness | `docs/evidence/lslam-perf-i4c/scripts/smoke_quad_short.sh` |
| World | earth aerial oval, quad, rigid payload, 5 m/s, quaternion |
| Runs | B0 (`f1`), B3 (`orb1000`) only — no new F0 |
| Stop | ≥25 s established mapping |
| **Actual steady span** | B0 **29.4 s**, B3 **29.5 s** |
| Artifacts | `artifacts/experiments/lslam-perf-i4d/{B0,B3}-QUAD/` |

---

## 12. Measured operational computational improvement

Primary: combined init+match **−1.44 ms**; total visual **−1.37 ms** vs B0.

Both-active subset (shared extract + detect_init>0.5 ms): B0 comb med 7.37 → B3 6.00 ms.

Match-only cost: B3 uses the same ORB1000 as shared extract (unified); B0 already used ORB1000 on match-only — B3 does not worsen that case.

---

## 13. Actual initialization and replenishment comparison

Live exclusion (not I4c.1 proxies):

| Metric | B0 | B3 |
|---|---:|---:|
| `n_orb_extract` med | 2047 | 1026 |
| `n_init_excl` med | 3 | 1 |
| Active landmarks med | 103 | 101 |
| Mean frame-to-frame Δfeats | +0.033 | +0.029 |
| Frames with extract but excl=0 | 124 | 217 |

Steady-state maps fill the image; post-exclusion candidates are naturally sparse for **both** modes (medians 1–3). B3 shows more zero-exclusion frames under aggressive live exclusion, but map size and replenishment rate remain comparable; accepted matches are **higher** for B3. No insufficient-map collapse observed (interrupts 0; feats stable ~100).

Table: `tables/initialization_robustness.csv`.

---

## 14. Matching and tracking robustness

| Metric | B0 | B3 |
|---|---:|---:|
| Accepted matches med | 52 | 56 |
| RANSAC hyps med | 1 | 1 |
| Interrupts | 0 | 0 |
| Short XY RMSE (m) | 0.33 | 0.22 |

No material unexplained tracking degradation. Run-to-run variability applies.

Table: `tables/tracking_robustness.csv`.

---

## 15. Regression results

- Focused B3 tests: PASS
- Existing F1-T / visual / RANSAC suite: PASS
- **52/52 CTest PASS**
- F0 default, B0 available, B3 activates
- Quaternion default; delayed init unchanged; FLANN/SSC unchanged; profiling default off

---

## 16. Exact files created or modified

**Modified**

- `src/localslam/src/ekf_visual_shared_orb.hpp` / `.cpp` — `Orb1000` mode + labels
- `src/localslam/src/ekf_visual_aux_methods.cpp` — unified `ensure_shared_orb_pool`; B3 init
- `src/localslam/src/ekf_visual_match_feats.cpp` — B3 full-pool match (no F1-T)
- `src/localslam/src/ekf.hpp` — helpers
- `src/localslam/src/localslam_component.cpp` — mode diagnostics
- `src/localslam/src/visual_profile.hpp` — `n_orb_extract`, `n_init_excl`, path=3
- `src/localslam/test/test_perf_i4c_shared_orb.cpp` — B3 tests
- `docs/evidence/lslam-perf-i4c/scripts/smoke_quad_short.sh` — `orb1000` mode

**Created**

- `docs/evidence/lslam-perf-i4d/REPORT.md`
- `docs/evidence/lslam-perf-i4d/tables/*.csv`
- `docs/evidence/lslam-perf-i4d/logs/*`

---

## 17. Remaining limitations

1. Delayed init still independent ORB.
2. Post-exclusion counts in steady state are low for both modes — longer oval would strengthen replenishment stats.
3. No ARM64 measurement.
4. Short smoke ≠ long-duration drift proof.
5. B0/F0 temporary selectors remain until I4-CLOSE.

---

## 18. Recommended final cleanup scope (I4-CLOSE — do not execute yet)

If B3 is promoted:

**Removable (B0-only):** F1-T `select_match_indices_f1*`, octave budget helper (if unused), ORB2000 shared extract branch, match-path gather, experimental `f1` selector (after cutover).

**Retain:** F0 independent paths (or as compatibility fallback for one release), delayed-init ORB, SSC/`Remove_close`, FLANN-LSH, frame-local pool, lazy extract.

**Simplest production target:** default shared ORB1000 pool (= today’s B3) with F0 optional fallback briefly, then remove F0 shared dual-path if unused.

---

## 19. GO / NO-GO for I4-CLOSE

**GO** for I4-CLOSE toward promoting B3 as the production shared-ORB architecture.

Reasons: simpler codepath, eliminates down-select, operational latency improvement vs B0, matching/tracking at least as good on short smoke, regressions green.

**Not authorized here:** changing the production default, deleting B0, committing, or pushing.

---

## Final technical summary

| Metric | B0 — F1-T | B3 — Shared ORB1000 |
|---|---|---|
| Actual extracted descriptors (med) | 2047 | 1026 |
| Actual matching descriptors (med) | 1026 | 1026 |
| ORB calls per shared frame | 1 (ORB2000) | 1 (ORB1000) |
| Matching down-selection | F1-T yes | **None** |
| ORB / detect_init med | ~4.8 ms | ~3.6 ms |
| Match prep med | 0.20 ms | **0.002 ms** |
| Combined init+match med/p95 | 7.37 / 8.57 | **5.93 / 7.12** |
| Total visual med/p95 | 8.91 / 10.34 | **7.54 / 9.06** |
| Candidates after live exclusion (med) | 3 | 1 |
| Active landmarks | 103 | 101 |
| Accepted observations | 52 | 56 |
| RANSAC hypotheses | 1 | 1 |
| Tracking interruptions | 0 | 0 |
| Short-segment XY error | 0.33 m | 0.22 m |
| Implementation complexity | Higher (F1-T + dual budget) | **Lower** |

1. Isolated savings vs B0: ≈0.84 ms combined front-end.
2. Operational savings vs B0: ≈1.4 ms combined / ≈1.4 ms total visual.
3. Down-selection and descriptor gather: **eliminated** on B3.
4. Init candidates after live exclusion: sparse for both; map size stable.
5. Replenishment/spatial: satisfactory; matches improved slightly.
6. Matching robustness: no regression; interrupts 0.
7. Smoke duration: ~29.5 s established mapping each.
8. Regression: **52/52 PASS**.
9. Files: §16.
10. Limitations: §17.
11. Cleanup: §18.
12. **GO for I4-CLOSE**; do not promote in I4d.
