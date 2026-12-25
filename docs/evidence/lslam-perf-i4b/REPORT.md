# LSLAM-PERF-I4b — Shared ORB feature-pool feasibility and performance evaluation

**Verdict: PASS (investigation) / GO for I4c experimental integration of F1 — NOT production promotion**
**Date:** 2026-12-25
**Baseline:** `fde7fde` + accepted I3a working tree
**Production policy:** F0 remains default; no promotion; no commit/push.

---

## 1. Executive summary

Three variants were compared on production 400×240 BGRA frames from I3a C1 (`OPENCV_NUM_THREADS=1`):

| Variant | Combined front-end median | vs F0 | Init SSC overlap | Match kp overlap | Exact Hamming BF assoc agree |
|---|---:|---:|---:|---:|---:|
| **F0** (production) | **8.14 ms** | — | 1.0 | 1.0 | 1.0 |
| **F1** (shared ORB2000 + octave down-select ≈1000) | **5.61 ms** | **−2.54 ms** | **1.0** | **0.97** | **~0.975** |
| **F2** (shared ORB2000, full match pool) | **6.44 ms** | −1.70 ms | 1.0 | 1.0 | **1.0** |

F2’s larger FLANN train pool (~2050 vs ~1025) roughly **doubles FLANN time** (1.14 → 2.11 ms), eroding ORB savings.

**Selected candidate: F1** — best latency, simple OpenCV-faithful down-select, near-F0 associations, exact descriptors on overlapping keypoints. **Class C** (controlled), not Class A.

In the I3a C1 oval, **~99.9% of frames** run both init and match ORB paths → shared extraction would apply almost always. Estimated total visual median: **13.05 → ~10.5 ms** (isolated front-end delta; short live smoke deferred to I4c).

---

## 2. Repository and build status

| Item | Value |
|---|---|
| HEAD | `fde7fde8615362c1cf50790115cb28bdbca9f34b` |
| Working tree | I3a + I4a/I4b evidence; production visual algorithms **unchanged** |
| OpenCV | 4.6.0 |
| Threads | OpenCV=1, OpenBLAS=1 |
| Images | I3a C1 sensors, 400×240 BGRA |
| Compiler | g++ -O2 -DNDEBUG for benches |

---

## 3. F0 production architecture (reference)

Sequence: `delete → init → match → correct`.

- Init: `ORB(2000).detect` → response sort → SSC(50,0.6) → border filter → `compute`.
- Match: `ORB(1000).detectAndCompute` → FLANN-LSH(12,20,2) knn=2 → ratio 0.75 → pixel innov.
- Both recreate ORB/FLANN objects each call.

---

## 4–5. F1 / F2 designs

**Shared pool (image-local only):** keypoints + aligned descriptor rows + optional init/match index lists. No state-dependent geometry cached.

**F1 matching down-select** (OpenCV 4.6.0 `orb.cpp`):

```
nfeaturesPerLevel[l] = round(nfeatures*(1-1/s)/(1-(1/s)^L) * (1/s)^l)
```

For `nfeatures=1000`, `s=1.2`, `L=8`: budgets `[217,181,151,126,105,87,73,60]` (sum 1000).
From the ORB2000 pool, keep top-`budget[octave]` by response per octave.

**F2:** use entire shared ~2000 candidates as FLANN train set.

**Conditional policy (evaluated, not production-wired):**

| Need | Extraction |
|---|---|
| Init + match | Shared ORB2000 |
| Match only | Keep ORB1000 |
| Init only | ORB2000 init path only |
| Neither | Skip |

I3a C1: **both ≈ 99.9%** of frames (`tables/conditional_extraction_workload.csv`).

---

## 6–7. Pool lifetime and initialization

Pool lifetime = current image only. Init still runs **before** match (map may grow). Matching must see newly initialized landmarks (policy preserved in architecture; not EKF-wired this slice).

Init from shared pool: SSC + border + **descriptor row identity** via (pt, octave, angle, response) match to pool indices — not coordinate-only.

**Result:** init candidate overlap vs F0 SSC set = **1.0** (textured frames). Descriptor Hamming on overlapping match keypoints F0↔F1 = **0 (exact)**.

`ORB.compute` can reorder/filter keypoints; F1/F2 avoid a second compute by indexing shared `detectAndCompute` rows.

---

## 8–11. Matching, FLANN, equivalence

### Same-image association probe (`matching_decisions_same_image.csv`)

Queries = every 5th F0 match descriptor; train = F0 / F1 / F2 pools; compare matched keypoint IDs `(x,y,octave)`.

| Matcher | Variant | Median agree vs F0 | only_F0 | disagree |
|---|---|---:|---:|---:|
| BF Hamming | F1 | ~199.5 / ~205 (~97.5%) | ~4.5 | ~1 |
| BF Hamming | F2 | 205 / 205 (100%) | 0 | 0 |
| FLANN-LSH | F1 | ~same as BF | ~same | ~same |
| FLANN-LSH | F2 | 100% | 0 | 0 |

Lost F1 associations are queries whose F0 partner keypoint was among the ~20–50 extras ORB1000 sometimes returns beyond the nominal 1000 budget (F0 `|kps|` ≈ 1019–1049 vs F1 exactly 1000).

### FLANN reproducibility

Same-image repeated FLANN on identical inputs: **self-agree = n_good** in the probe. Earlier cross-run variability in a weak fixture was not used for verdicts. Offline BF Hamming used as exact reference; FLANN not replaced.

### Feature comparison

- F1 contains **≥97%** of F0 match keypoints (median).
- F2 contains **100%** of F0 match keypoints.
- Shared ORB2000 ≠ bit-identical detect set to separate ORB2000+ORB1000 pipelines in all cases, but init SSC sets matched completely in this corpus.

---

## 12–13. Computational benchmarks

`tables/frontend_benchmarks.csv`, `aggregate_summary.csv`, `plots/frontend_variants.png`.

| Metric | F0 | F1 | F2 |
|---|---:|---:|---:|
| Combined front-end (ORB+select+FLANN) | 8.14 | **5.61** | 6.44 |
| ORB-related path | 7.02 | 4.54 | 4.36 |
| FLANN | 1.14 | 1.09 | **2.11** |
| Match-only (ORB1000+FLANN) | 4.65 | (use ORB1000) | — |

**F2 does not win:** extra FLANN cost offsets most of the second-ORB savings.

Unrelated opts (FLANN object persistence, `P.resize` batching) were **not** mixed into the comparison.

---

## 14. Selected candidate

**F1** — rationale:

1. Largest front-end saving (−2.54 ms).
2. Association quality close to F0 (~97.5% BF agree).
3. Init selection identical on this corpus.
4. Down-select uses documented OpenCV budget math (portable, not fragile internals).
5. Simpler than trying bit-exact ORB1000 emulation.

F2 reserved as “simplest pool” if a future study prefers perfect subset containment over FLANN cost.

---

## 15–16. Experimental integration and short ops

**Not wired into LocalSLAM this slice** (keeps production default pristine and avoids coupling to uncommitted I3a).

Operational savings **estimated** from I3a C1 stage profile + 99.9% both-path frequency + isolated −2.54 ms → total visual **~13.05 → ~10.5 ms**.

**I4c** should add an explicit opt-in experimental path (`LSLAM_SHARED_ORB=f1` or build flag), keep F0 default, and run the brief’s 20–30 s established-mapping smoke.

---

## 17–19. Robustness, complexity, risks

| Risk | Assessment |
|---|---|
| Init policy drift | Low on corpus (overlap 1.0); still verify with `Remove_close` + live map |
| Match association drift | ~2.5% query-level loss vs F0 on self-descriptors; monitor accepted obs counts live |
| FLANN approx | Same class as F0; BF confirms F1≈F0 |
| OpenCV version | Budget formula checked against 4.6.0 `orb.cpp`; re-verify on ARM64 OpenCV |
| Map exclusion / PredictedPoint | Not in isolated SSC bench — must use production `Remove_close` in I4c |
| New landmarks same frame | Architecture keeps init-before-match; must be regression-tested in I4c |

Complexity: **low** (one extract + index lists + octave trim).

---

## 20. Regression

No production source changes → no full CTest campaign required. Benches are standalone. I3a tree untouched by algorithm edits.

---

## 21–23. Files, recommendation, limitations

**Created:** `docs/evidence/lslam-perf-i4b/**` (REPORT, tables, plots, scripts).
**Modified for roadmap:** `docs/design/localslam-computational-performance.md` (pointer to I4b).
**Not modified:** LocalSLAM visual production sources.

**Recommended I4c scope:**

1. Opt-in F1 shared pool in `Visual_update_e` / helpers; F0 default.
2. Conditional extraction (ORB1000 when init inactive).
3. Production `Remove_close` + same-frame new-landmark matching tests.
4. Short 20–30 s OpenBLAS×1 smoke vs F0.
5. Do **not** enable F2 in production without revisiting FLANN cost.

**Limitations:** no live EKF smoke this slice; association probe uses self-descriptor queries (strong for pool fidelity, weaker than full landmark×pose fixtures); delayed-init path not re-exercised.

---

## 24. Acceptance

- [x] F0 reference reproducible
- [x] F1 and F2 evaluated
- [x] Keypoint↔descriptor correspondence
- [x] Feature-selection differences characterized
- [x] Init decision comparison
- [x] Matching decision comparison (BF + FLANN)
- [x] Complete front-end latency comparison
- [x] Conditional extraction frequency
- [x] Evidence-based recommendation (F1)
- [x] F0 default preserved; no production promotion

**GO for I4c experimental integration of F1; NO-GO for silent production default change.**

---

## 25. Final technical summary

| Metric | F0 | F1 | F2 |
|---|---|---|---|
| ORB invocations (both active) | 2 | **1** | **1** |
| Init candidates (SSC) | ~15–50 | same overlap 1.0 | same |
| Match candidates | ~1020–1050 | **1000** | ~2050 |
| Init candidate agreement | — | **1.0** | **1.0** |
| Descriptor agreement (overlap) | — | **exact** | exact on subset |
| Accepted assoc agree (BF, self-q) | — | **~97.5%** | **100%** |
| ORB-path latency | 7.02 | 4.54 | 4.36 |
| FLANN latency | 1.14 | 1.09 | 2.11 |
| Combined front-end | 8.14 | **5.61** | 6.44 |
| Matching-only | 4.65 | keep ORB1000 | — |
| Complexity | baseline | low | lowest shared |
| Class | ref | **C** | **C** |

1. Single ORB extraction: **practically feasible** when both paths active.
2. ORB1000 budget: **approximately** via per-octave response trim (not bit-identical count).
3. F2 larger pool: **does not improve** BF association vs F0 on this probe; **hurts** FLANN cost.
4. Isolated saving: **−2.54 ms** front-end (F1).
5. Both-path frequency: **~99.9%** (I3a C1).
6. Short ops: **estimated** −2.5 ms total visual; live smoke → I4c.
7. Robustness: init strong; match ~2.5% self-assoc loss.
8. Preferred: **F1**.
9. Risks: live `Remove_close`, ARM64 OpenCV, accepted-obs monitoring.
10. **I4c:** opt-in F1 + short smoke; hygiene opts optional/separate.
11. Regression: N/A (no production code).
12. **GO/NO-GO:** **GO for I4c F1 experiment; NO-GO production default.**
