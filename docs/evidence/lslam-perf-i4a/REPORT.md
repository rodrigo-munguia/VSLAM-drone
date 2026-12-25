# LSLAM-PERF-I4a — Deep visual initialization and matching computational audit

**Verdict: PASS / GO (audit only — no production algorithm changes)**
**Date:** 2026-12-25
**Committed baseline:** `fde7fde8615362c1cf50790115cb28bdbca9f34b`
**Working tree:** accepted I3a + this audit evidence (uncommitted); **no commit/push**.

---

## 1. Executive summary

After I1–I3a, visual **matching** and **initialization** dominate LocalSLAM visual latency (~89% of stage medians). Using the **current I3a OpenBLAS×1 C1** profile (400×240 BGRA, `OPENCV_NUM_THREADS=1` in production params):

| Stage (steady `n_feats≥50`) | Median ms |
|---|---:|
| Match ORB `detectAndCompute` | 4.64 |
| Init ORB detect+SSC+compute | 4.44 |
| Match non-ORB (FLANN+proj+assoc) | 2.06 |
| Visual EKF correction | 1.30 |
| Init non-ORB (geometry+`P.resize`) | 0.37 |
| Delete | 0.19 |
| **Total visual** | **13.05** |

**Key finding:** Init and match each create a **separate ORB** on the **same** `frame->image` with **identical pyramid/score params but different `nfeatures` (2000 vs 1000)** and **different selection policies**. Complete detection reuse is **not Class-A equivalent**. A single `ORB(2000) detectAndCompute` experimental path cuts isolated sequential ORB work **6.91 → 4.41 ms (~2.5 ms)** but changes the match candidate pool (**Class C**).

Highest-value **equivalent** next work is smaller hygiene (persistent ORB/FLANN objects, descriptor prealloc, batched `P.resize`). Highest-value **impact** option needs a controlled Class-C shared-ORB slice with decision-equivalence gates.

---

## 2. Repository and build status

| Item | Value |
|---|---|
| HEAD | `fde7fde` (I2-CLOSE) |
| I3a | Present uncommitted (`ekf_quat_attitude.cpp`, prediction rollback, tests, evidence) |
| OpenCV | 4.6.0 (`pkg-config` / `cv2`) |
| Production OpenCV threads | `OpenCV_num_threads: 1` (`localslam_params.yaml`) |
| BLAS | OpenBLAS×1 via `ensure_localslam_blas` |
| Image | 400×240 BGRA (I3a C1 sensors) |
| Init method | `undelayed_range` |
| Candidate budget | `Images_number_candidate_points_detected: 50` |

No production estimator/ORB/policy source changes in this slice. No mandatory dual-backend regression (read-only + benches).

---

## 3. Current visual computational profile

Source: `artifacts/experiments/lslam-perf-i3a/C1-QUAD/visual.csv` (I3a C1, OpenBLAS verified). Tables: `tables/frontend_stage_timing.csv`.

```
total ≈ delete + init + match + correct
init  ≈ detect_init + geometry/augment
match ≈ detect_match + FLANN + projection/gating
```

Historical I2 medians (match 6.00 / init 3.75 / correct 1.15 / total 10.95) differ from I3a C1 live totals; **this audit uses I3a C1 as the current profile**.

---

## 4. Source-derived visual execution pipeline

Orchestrator: `EKF::Visual_update_e` (`ekf_visual_update.cpp`).

```mermaid
flowchart TD
  A[Visual_delete_feats] --> B{undelayed_range and range and vel?}
  B -->|yes| C[Get_img_points ORB2000 + SSC + Remove_close]
  C --> D[Horizontal-plane init + P.resize per feat]
  B -->|no / delayed alt| E[optional delayed / anchors]
  D --> F[Match: project landmarks]
  E --> F
  F --> G[ORB1000 detectAndCompute]
  G --> H[FLANN-LSH knn + ratio 0.75]
  H --> I[Pixel innov gate]
  I --> J{n_matches > 3?}
  J -->|yes| K[Visual_update With/WO val]
  J -->|no| L[skip correct]
```

**Authoritative order:** delete → **init** → **match** → correct.
See `tables/visual_pipeline_inventory.csv`.

Init **does** mutate `x`/`P`/`FeatsDATA` before matching. Matching therefore sees newly initialized landmarks. Init exclusion (`Remove_close_points`) uses `PredictedPoint` from the **previous** match, not the current-frame ORB — so **same-frame image ORB sharing is not blocked by estimator linearization**, but match **behavior** depends on the post-init map.

---

## 5. ORB invocation inventory

| ID | Location | API | nfeatures | Other params | Mask | Lifetime |
|---|---|---|---:|---|---|---|
| ORB-INIT | `Get_img_points_for_init_feats` | `detect` then `compute` | **2000** | scale 1.2, levels 8, edge 16, WTA_K 2, FAST_SCORE, patch 31, fastTh 5 | none | `ORB::create` **every call** |
| ORB-MATCH | `Visual_match_feats_by_descriptors_e` | `detectAndCompute` | **1000** | **same** except nfeatures | empty `cv::Mat()` | `ORB::create` **every call** |

No other active LocalSLAM ORB sites in the visual update path.
Table: `tables/orb_invocation_inventory.csv`.

**Confirmed (source):** parameters above; SSC after init detect (`Ssc`, numRetPoints=50, tol=0.6); `Remove_close` vs mapped `PredictedPoint`.
**Inferred (OpenCV):** internal grayscale conversion / pyramid when multi-channel image is passed; per-level feature budgets depend on `nfeatures`.

---

## 6–9. Compatibility and reuse candidates

Matrix: `tables/orb_compatibility_matrix.csv`.

| Candidate | Feasible as Class A? | Finding |
|---|---|---|
| **A** Shared image prep | Yes, tiny | Same `frame->image`; explicit gray ≈0.02 ms; BGRA vs gray ORB latency ≈same |
| **B** Shared complete detections | **No** | 2000 vs 1000 + SSC vs “all ORB kps” |
| **C** Descriptor reuse | Only after shared detect | Init describes filtered set; match describes full candidate set |
| **D** Shared pyramid via public OpenCV | **Impractical** | No public API to share pyramid across two `ORB` instances without custom ORB |
| **E** Shared pool + independent selection | **Class C** | Changing detect budget or filtering vs masked/nfeatures policy changes feature sets |

**Isolated experiments** (`tables/isolated_candidate_benchmarks.csv`, `OPENCV_NUM_THREADS=1`, I3a C1 images):

| Op | Median ms |
|---|---:|
| Init path (detect2000+SSC+compute) | 3.46 |
| Match `detectAndCompute(1000)` | 3.54 |
| Both sequential | 6.91 |
| Shared `detectAndCompute(2000)` + SSC subset | 4.41 |
| FLANN-LSH knn (~80 queries) | 1.37 |

Feature checks: init SSC sets from shared-2000 **overlap fraction ≈ 1.0** vs production init path on textured frames; **all ORB(1000) keypoints appear inside ORB(2000)** sets — but using **2000 FLANN train descriptors is not association-equivalent** (Class C).

---

## 10. Feature initialization dependencies

- Active path: `Visual_update_e_init_feat_wr` + `Get_img_points_for_init_feats`.
- Gates: range undelayed permission, `Visual_update_min_vel_for_update_feats`.
- Geometry: horizontal-plane λ from range; Jacobians via `Jac_visual_init_feat_wr_horizontal`.
- **Per feature:** `x.resize(+3)`, `P.resize(+3,+3)` — repeated full covariance reallocations when multiple landmarks initialize in one frame.
- Pose (`Rn2r`, `Rc2n`) recomputed inside the per-feature loop (easy hoist).

---

## 11–13. Matching, geometry, memory

**Matching breakdown** (`tables/matching_cost_breakdown.csv`):

1. ORB `detectAndCompute(1000)` — ops median **4.64 ms**
2. FLANN-LSH (`LshIndexParams(12,20,2)`), **new matcher every call** — isolated **~1.4 ms**
3. Landmark projection + pixel innov (`Images_max_innov_pixels`) + keyframe select — remainder of match

**Projection:** `Tn2c` / rotations recomputed per landmark/anchor; hoist is Class A but **µs-scale** (`tables/geometry_alloc_bench.csv`).

**Descriptor prep:** landmark/anchor descriptors `push_back`’d into a growing `cv::Mat` each frame — Class A preallocate.

**Matcher:** index rebuilt on current-frame candidates (necessary); object construction is redundant (Class A).

**Covariance:** at dim≈313, five sequential `P.resize(+3)` ≈ **0.70 ms** vs one batched resize ≈ **0.30 ms** (isolated). Ops `init_non_orb` median **0.37 ms** → benefit appears when several landmarks init in one frame.

---

## 14–16. Equivalence summary

| Claim | Result |
|---|---|
| Identical ORB detect for init & match | **False** (nfeatures + selection) |
| Descriptor identity reuse without shared detect | **False** |
| Shared ORB2000 preserves init SSC set (isolated) | **Likely** (overlap ≈1) |
| Shared ORB2000 preserves match associations | **False** if all 2000 used as FLANN train |
| Persistent ORB/FLANN objects | **Class A** (expected) |
| Batched `P.resize` with same block fill order | **Class A** (math care) |

Tables: `feature_equivalence.csv`, `decision_equivalence.csv`.

---

## 17. Operational policy

No new Webots campaign. Profile recovered from I3a C1 oval (representative established mapping, OpenBLAS×1, quaternion). Sufficient for this audit.

---

## 18. Ranked optimization opportunities

Full matrix: `tables/optimization_opportunities.csv`.

| Priority | ID | Class | Opportunity | Est. ops impact |
|---|---|---|---|---|
| 1 (discuss) | I4A-01 | **C** | Single shared ORB2000 serving init+match with policy-preserving downselect | ~2.5–3.5 ms if both paths active |
| 2 | I4A-02 | A | Reuse `FlannBasedMatcher` instance | small |
| 3 | I4A-03 | A | Persistent `ORB` objects | small |
| 4 | I4A-06 | A | Batched covariance resize for multi-init | ~0.1–0.5 ms when K>1 |
| 5 | I4A-07 | A | Preallocate descriptor Mat | small |
| 6–8 | I4A-04/05/09 | A | Hoist pose; optional shared gray | negligible |
| defer | I4A-10 | B | Match projects without Jac; correction/RANSAC recompute projections+Jacobians | uncertain vs ORB; stale-state risk |

Do **not** add I4A-01 + “eliminate both ORB costs” as independent savings — they are the **same** detection work.

[Visual front-end audit](a64e4f41-8ecb-4316-b45a-491f9be1eff4) independently confirmed the same pipeline/ORB facts and highlighted I4A-10 (match→correction geometry recomputation).

---

## 19. Expected practical benefits

| Bundle | Matching | Init | Combined visual (non-overlapping) |
|---|---|---|---|
| Class A hygiene only | ≲0.3–0.5 ms | ≲0.2–0.5 ms | **≲1 ms** typical |
| Class C shared ORB (if approved & validated) | replaces match ORB | replaces init ORB detect | **~2.5–4 ms** when both run |
| Unaffected | correction ~1.3 ms, delete ~0.2 ms | | floor remains |

No Raspberry Pi claims without device data.

---

## 20. Recommended next implementation slice

**I4b — Visual front-end Class-A hygiene + gated shared-ORB investigation**

1. **Implement (production):** persistent ORB + FLANN objects; descriptor Mat preallocation; hoist init/match pose; batched `P.resize` when initializing K>1 landmarks with equivalence tests.
2. **Experiment (non-production first):** shared `ORB(2000) detectAndCompute` with an explicit match down-select strategy; require decision-equivalence fixtures before any production promotion.
3. **Do not** silently replace FLANN with BFMatcher or change SSC/nfeatures without approval.

If the user prefers a **minimal** slice: **I4b-A only** (hygiene), defer shared ORB to **I4c**.

---

## 21. Build / regression

Audit-only + standalone benches. Production LocalSLAM sources for algorithms **unchanged**. I3a working tree preserved. Profiling remains disabled by default (existing `LSLAM_VISUAL_PROFILE`).

---

## 22. Documentation and evidence

| Artifact | Path |
|---|---|
| This report | `docs/evidence/lslam-perf-i4a/REPORT.md` |
| Tables | `docs/evidence/lslam-perf-i4a/tables/*.csv` |
| Plots | `docs/evidence/lslam-perf-i4a/plots/{frontend_breakdown,orb_candidates,top_costs}.png` |
| Benches | `docs/evidence/lslam-perf-i4a/scripts/{orb_frontend_bench,geometry_alloc_bench}.cpp` |
| Runtime images | `artifacts/experiments/lslam-perf-i3a/C1-QUAD/...` (untracked) |

---

## 23. Acceptance

- [x] Source-derived pipeline inventory
- [x] Both ORB paths characterized
- [x] Shared vs incompatible computation identified
- [x] Matching/init costs quantified (ops + isolated)
- [x] Descriptor / matcher / geometry / `P.resize` investigated
- [x] Isolated experiments + feature overlap checks
- [x] Equivalence classification evidence-based
- [x] Ranked opportunities + next-slice recommendation
- [x] No unauthorized production algorithm changes

---

## 24. Final technical summary

1. **Sequence:** delete → init (ORB2000+SSC) → match (ORB1000+FLANN) → correct.
2. **Top five costs:** match ORB; init ORB; match FLANN/assoc; visual correct; init augment.
3. **Matching:** ORB ≈4.6 ms; non-ORB ≈2.1 ms (FLANN≈1.4 ms isolated).
4. **Init:** ORB path ≈4.4 ms; non-ORB ≈0.37 ms.
5. **ORB differences:** nfeatures 2000 vs 1000; detect+SSC+compute vs detectAndCompute; selection policies differ.
6. **Complete detection reuse:** **not Class-A feasible**.
7. **Descriptor reuse:** only after shared detect; init is a subset.
8. **Pyramid reuse:** not practical via public OpenCV.
9. **Matcher:** must retrain per frame; **reuse matcher object** Class A.
10. **Geometry:** hoist pose/Tn2c Class A, tiny latency.
11. **Covariance:** per-landmark `P.resize` → batch when K>1 Class A.
12. **Top equivalent opts:** FLANN/ORB persistence, batched `P.resize`, descriptor prealloc, pose hoist, optional shared gray.
13. **Class C needing approval:** shared ORB2000; BFMatcher; global-detect-then-filter policies.
14. **Shared ORB benefit:** ~2.5 ms isolated sequential ORB; ops ~2.5–4 ms if both paths hot.
15. **Next slice:** I4b hygiene (+ optional gated shared-ORB study).
16. **Files:** evidence tree under `docs/evidence/lslam-perf-i4a/` only (plus design roadmap note).
17. **Blockers:** none for audit closure; shared-ORB needs user approval.
18. **GO/NO-GO:** **GO** (audit complete).
