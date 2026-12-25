# LSLAM-PERF-I4c.1 — Shared ORB feature-budget sensitivity and architecture simplification

**Verdict: PASS (investigation) / GO for I4d experimental integration of B3 — NOT production promotion**
**Date:** 2026-12-25
**Baseline:** `fde7fde` + accepted I3a + experimental I4c (F1-T) working tree
**Mode:** Isolated feature-budget experiments on recorded images
**Production:** F0 default and I4c F1-T experimental path **unchanged**
**Operational smoke:** Not required — isolated evidence sufficient for recommendation

---

## 1. Executive summary

Compared shared-ORB budgets B0–B5 on a compact multirotor + fixed-wing recorded corpus (58 textured frames). **B3 (shared ORB1000, full pool for matching)** is the preferred architecture:

| Finding | Evidence |
|---|---|
| B3 matching pool ≡ independent ORB1000 | Overlap **1.000**, exact descriptor agree **1.000**, count Δ **0** |
| Init after full production selection | B3 **32.3** excl. candidates vs B0 **29.5**; **0** insufficient frames for all variants |
| Spatial coverage (8×8 occupied frac) | B3 **0.457** ≥ B0 **0.418** |
| Cross-image FLANN accepts vs B0 | B3 mean accept **29.17** (= B0); lost/extra ≈ 0.03 |
| Combined front-end median | B0 **5.19** → B3 **4.35** ms (**−0.84** vs B0 F1-T) |
| Complexity | B3 removes F1-T down-select, tie logic, and dual extract budgets |

B4/B5 are faster but cut the historical matching budget and lose ~1.8 associations per query set — not selected on speed alone.

**Recommendation:** Prefer **B3** for I4d experimental integration. Retain B0 F1-T until B3 is validated live. Do not promote.

---

## 2. Current F1-T baseline (B0)

I4c experimental path (`LSLAM_SHARED_ORB=f1`):

- Shared ORB2000 when undelayed init + match active
- F1-T per-octave down-select ≈1000 + boundary ties
- SSC(50, 0.6) + `Remove_close_points`
- Match-only → independent ORB1000
- Order: delete → init → match → correct

Operational I4c (reference): combined init+match 7.01 ms, total visual 8.34 ms.

This slice **did not modify** production or the F1-T implementation — investigation scripts only.

| Item | Value |
|---|---|
| HEAD | `fde7fde8615362c1cf50790115cb28bdbca9f34b` |
| OpenCV | 4.6.0 |
| Threads | OpenCV=1, OpenBLAS=1 |
| Compiler (bench) | g++ -O2 -DNDEBUG |
| Image format | 400×240 BGRA → gray |

---

## 3. Experimental feature-budget configurations

| Variant | Shared ORB `nfeatures` | Matching pool | SSC |
|---|---:|---|---:|
| **B0** | 2000 | F1-T 1000+ties | 50 |
| **B1** | 1500 | F1-T 1000+ties | 50 |
| **B2** | 1200 | F1-T 1000+ties | 50 |
| **B3** | 1000 | **Complete pool** | 50 |
| B4 | 1000 | F1-T 750+ties | 50 |
| B5 | 750 | Complete pool | 50 |

All other ORB params unchanged: scale 1.2, levels 8, edge 16, WTA 2, FAST_SCORE, patch 31, fastThresh 5.

Table: `tables/variant_configuration.csv`.

---

## 4. Representative image corpus and limitations

| Source | Role | Picked (strided) |
|---|---|---:|
| I3a C1 QUAD sensors | Multirotor oval / turns | 24 |
| I2 QUAD-B1 | Multirotor repeat | 12 |
| I2 FW-B1 | Fixed-wing | 16 |
| `.fw-a6a-data/fixed` | Additional FW attitudes | 8 |
| **Used after texture filter** | ORB1000 ≥ 50 kps | **58** |

**Limitations:**

- No durable EKF map snapshots / historical landmark descriptors — matching uses prior-frame init descriptors as cross-image queries (better than same-image self-probe; still not full live tracking).
- Existing-feature exclusion uses prior-frame B0 init points (or ORB1000 scatter) as mapped proxies — not live predicted coordinates.
- Low-texture coverage limited to naturally blank/startup frames (filtered out when ORB empty).
- Did not invent new missions.

---

## 5. Actual feature and descriptor counts

| Variant | Mean extracted | Mean match pool | Overlap vs indep. ORB1000 |
|---|---:|---:|---:|
| B0 | 2066.8 | 1033.1 | 1.000 |
| B1 | 1550.6 | 1033.1 | 1.000 |
| B2 | 1241.2 | 1033.1 | 1.000 |
| **B3** | **1033.1** | **1033.1** | **1.000** |
| B4 | 1033.1 | 776.4 | 0.752 |
| B5 | 776.4 | 776.4 | 0.752 |

**B3 vs independent ORB1000:** exact descriptor agree **1.000**, count delta **0.00**. The complete B3 pool can feed FLANN without F1-T subset construction (bench still copies indices for timing uniformity; integration can pass pool descriptors directly).

Requested `nfeatures` ≠ returned count (ORB overshoot ≈ +3% at 1000).

Table: `tables/feature_counts.csv`.

---

## 6. Initialization candidate availability

Production-like chain: response sort → SSC(50,0.6) → border (e_b=21) → exclude within 10 px of mapped proxies.

| Variant | After SSC | After border | After exclusion | Frac frames &lt;5 excl. |
|---|---:|---:|---:|---:|
| B0 | 39.3 | 33.9 | **29.5** | **0** |
| B1 | 42.5 | 37.5 | 32.1 | 0 |
| B2 | 42.8 | 38.2 | 32.7 | 0 |
| **B3** | 42.1 | 37.9 | **32.3** | **0** |
| B4 | 42.1 | 37.9 | 32.3 | 0 |
| B5 | 42.6 | 38.7 | 32.9 | 0 |

ORB2000 is **not** required for SSC to return a full candidate set on this corpus. After exclusion, B3 retains **more** eligible points than B0 on average (SSC binary-search behavior on denser pools can return slightly fewer).

Table: `tables/initialization_candidate_comparison.csv`.

---

## 7. Spatial coverage comparison

After exclusion (8×8 grid occupied fraction; median NN spacing):

| Variant | Occupied frac | Med NN (px) |
|---|---:|---:|
| B0 | 0.418 | (see table) |
| B1 | 0.453 | |
| B2 | 0.464 | |
| **B3** | **0.457** | |
| B5 | 0.464 | |

Overlays (B0 green / B2 orange / B3 red; mapped = yellow crosses): `plots/overlay_00.png` … `overlay_05.png`.

B3 does **not** collapse to a corner-clump after exclusion relative to B0.

Table: `tables/spatial_coverage.csv`.

---

## 8. Existing-feature exclusion results

Mapped proxies = previous-frame B0 init candidates when available. Exclusion distance = production `Images_minimun_distance_new_points` (10 px).

All variants keep mean post-exclusion counts ≫ replenishment needs; **zero** frames with &lt;5 remaining candidates.

---

## 9. Matching behavior comparison

FLANN-LSH (12,20,2), ratio 0.75; queries = up to 40 descriptors from current-frame init selection (cross-pool stand-in for landmarks).

| Variant | Mean accepts | Mean lost vs B0 | Mean extra vs B0 |
|---|---:|---:|---:|
| B0 | 29.17 | — | — |
| B1 | 29.16 | 0.05 | 0.03 |
| B2 | 29.21 | 0.02 | 0.05 |
| **B3** | **29.17** | **0.03** | **0.03** |
| B4 | 27.34 | **1.90** | 0.07 |
| B5 | 27.40 | **1.88** | 0.10 |

B0–B3 matching fidelity is equivalent at this probe. B4/B5 show a clear association loss from the smaller train set.

**Not** claimed as long-duration tracking robustness.

Table: `tables/matching_comparison.csv`.

---

## 10. Feature persistence findings

Image-level proxy: fraction of current post-exclusion candidates within 15 px of next-frame B0 exclusion set ≈ **0.29–0.31** across B0–B5 (no material B3 degradation).

Not estimator landmark lifetime.

---

## 11. Computational benchmark results

Warm-up + interleaved reps; I/O excluded; `OPENCV_NUM_THREADS=1`.

| Variant | ORB med | Down-select med | FLANN med | **Combined med / p95** |
|---|---:|---:|---:|---:|
| B0 | 3.96 | 0.147 | 1.06 | **5.19 / 5.55** |
| B1 | 3.62 | 0.124 | 1.06 | 4.81 / 5.19 |
| B2 | 3.40 | 0.111 | 1.05 | 4.55 / 4.88 |
| **B3** | **3.25** | **0.065**† | 1.06 | **4.35 / 4.70** |
| B4 | 3.24 | 0.086 | 0.83 | 4.14 / 4.42 |
| B5 | 3.06 | 0.049 | 0.83 | 3.91 / 4.22 |

† B3 “down-select” is index/descriptor gather of the full pool; true integration can avoid the copy.

ORB does **not** scale linearly with `nfeatures` (pyramid/detection dominate). B3 saves **≈0.84 ms** vs B0 combined; B5 saves more but with matching cost.

Table: `tables/frontend_latency.csv`.

---

## 12. Simplified ORB1000 architecture assessment (B3)

Intended path:

`ORB1000.detectAndCompute → frame-local pool → SSC/Remove_close (init) + full pool (FLANN match)`

Eliminates:

- Dual extract budgets (2000 vs 1000)
- Per-octave F1-T down-selection and boundary-tie handling
- Matching descriptor subset construction (optional zero-copy)

Preserves: init-before-match order, lazy extract, eligibility gates, delayed-init F0 path (I4c), FLANN-LSH, SSC params.

**Identity:** B3 pool matches independent ORB1000 bit-for-bit on overlapping keypoints in this corpus when both run `detectAndCompute(1000)` on the same gray image. Do not assume this across OpenCV versions without re-check.

---

## 13. Conditional extraction complexity comparison

| Concern | B0 (F1-T) | B3 (ORB1000 shared) |
|---|---|---|
| Extract when init+match | ORB2000 | ORB1000 |
| Extract when match-only | ORB1000 | ORB1000 (same) |
| Down-select | Required | None |
| Code surface | Env mode + F1-T + dual paths | Single budget; simpler pool consumer |
| Risk | Extra Class-C candidate set vs historical ORB1000 match | Init pool smaller than historical ORB2000 detect |

B3 collapses match-only and shared extract to the same ORB1000 call pattern.

---

## 14. Candidate ranking and recommendation

| Rank | Variant | Rationale |
|---:|---|---|
| **1** | **B3** | Simplest; ORB1000 identity; init/spatial/match ≈ best; −0.84 ms vs B0 |
| 2 | B2 | Good latency; still carries F1-T |
| 3 | B1 | Mild gain; still F1-T |
| 4 | B0 | Retain as experimental reference until B3 live-checked |
| 5 | B4 | Matching budget cut — extra algorithmic change |
| 6 | B5 | Fastest but matching + init extract cut |

**Prefer B3.** ORB2000 is not justified on this evidence for initialization coverage or matching fidelity.

Table: `tables/candidate_assessment.csv`.

---

## 15. Operational verification

**Not performed.** Isolated init/match/latency/spatial evidence is sufficient to select B3 for I4d. A short B0-vs-B3 smoke belongs in I4d, not this investigation.

---

## 16. Regression results

Production estimator sources were **not modified**. Prior I4c suite remains the regression baseline (**52/52**). Investigation binaries are standalone under `artifacts/tmp/lslam-perf-i4c1/`.

---

## 17. Exact files created or modified

**Created (evidence only)**

- `docs/evidence/lslam-perf-i4c1/REPORT.md`
- `docs/evidence/lslam-perf-i4c1/scripts/budget_sensitivity_bench.cpp`
- `docs/evidence/lslam-perf-i4c1/tables/*.csv`
- `docs/evidence/lslam-perf-i4c1/plots/overlay_*.png`
- `docs/evidence/lslam-perf-i4c1/logs/*`

**Modified:** none in LocalSLAM production sources.

---

## 18. Remaining limitations and blockers

1. Cross-image association probe ≠ live EKF landmark tracking.
2. Mapped exclusion proxies ≠ live predicted feature coordinates.
3. No ARM64 portability measurement.
4. B3 live operational delta vs F1-T B0 not yet measured.
5. OpenCV-version sensitivity of ORB1000 overshoot / detectAndCompute identity.

**Blockers for production promotion:** I4d integration + short smoke + product decision. None block the investigation PASS.

---

## 19. Recommended scope for I4d

1. Add experimental selector for B3 (e.g. extend `LSLAM_SHARED_ORB` with `f1b3` / `orb1000`, or replace `f1` after review) while **keeping F0 default** and **retaining B0 F1-T** until cutover.
2. Wire shared ORB1000 pool: init via existing SSC/`Remove_close`; match uses full pool (no F1-T).
3. Match-only frames: same ORB1000 (unify extract).
4. Focused unit tests: pool≡ORB1000 identity; no down-select path; lifecycle.
5. Short operational smoke: B0 vs B3 only, 20–30 s established mapping.
6. Do **not** promote; do not change FLANN/SSC/EKF.

---

## Final technical summary

| Metric | B0: 2000/1000 | B1: 1500/1000 | B2: 1200/1000 | B3: 1000/all | B4: 1000/750 | B5: 750/all |
|---|---:|---:|---:|---:|---:|---:|
| Actual extracted descriptors | 2067 | 1551 | 1241 | **1033** | 1033 | 776 |
| Actual matching descriptors | 1033 | 1033 | 1033 | **1033** | 776 | 776 |
| SSC-selected candidates | 39.3 | 42.5 | 42.8 | 42.1 | 42.1 | 42.6 |
| Candidates after exclusion | 29.5 | 32.1 | 32.7 | **32.3** | 32.3 | 32.9 |
| Spatial coverage (8×8 frac) | 0.418 | 0.453 | 0.464 | **0.457** | 0.457 | 0.464 |
| Insufficient-candidate frames | 0 | 0 | 0 | **0** | 0 | 0 |
| Accepted associations (probe) | 29.17 | 29.16 | 29.21 | **29.17** | 27.34 | 27.40 |
| ORB median/p95 (ms) | 3.96/4.24 | 3.62/3.90 | 3.40/3.64 | **3.25/3.50** | 3.24/3.44 | 3.06/3.31 |
| FLANN median/p95 (ms) | 1.06/1.15 | 1.06/1.22 | 1.05/1.12 | **1.06/1.14** | 0.83/0.88 | 0.83/0.90 |
| Combined front-end med/p95 | 5.19/5.55 | 4.81/5.19 | 4.55/4.88 | **4.35/4.70** | 4.14/4.42 | 3.91/4.22 |
| Implementation complexity | F1-T + dual budget | F1-T | F1-T | **Lowest** | F1-T 750 | Low / cut match |

1. **ORB2000 justified?** No — not for init coverage or match fidelity on this corpus.
2. **ORB1000 init coverage?** Yes — post-exclusion candidates and spatial coverage ≥ B0.
3. **Eliminate matching down-selection?** Yes under B3; pool ≡ historical ORB1000 match set.
4. **Computational savings vs B0:** ≈ **0.84 ms** combined front-end median (isolated).
5. **Init trade-offs:** None adverse observed; B3 slightly more excl. candidates.
6. **Matching trade-offs:** B3 ≈ B0; B4/B5 lose ~1.8 accepts.
7. **Preferred:** **B3**.
8. **Additional ops verification?** Yes — short B0 vs B3 smoke in **I4d** (not this slice).
9. **Files:** evidence-only under `docs/evidence/lslam-perf-i4c1/`; production untouched.
10. **I4d:** integrate experimental B3; retain F0 + B0; short smoke; no promote.
11. **GO/NO-GO:** **GO** for I4d B3 experimental work; **NO-GO** for production promotion now.
