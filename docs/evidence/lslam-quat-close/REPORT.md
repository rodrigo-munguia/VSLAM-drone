# LSLAM-QUAT-CLOSE — Repository hygiene and validated baseline commit

**Slice:** LSLAM-QUAT-CLOSE  
**Predecessor:** LSLAM-QUAT-A8 (PASS)  
**Previous baseline:** `31b3721d13af01cd352a6c636f6fdd58e2da123a`  
**Amendment:** Quaternion promoted to **production default** (Euler remains supported)  
**Date:** 2026-12-25  
**Verdict:** **PASS**  
**Push:** **not performed**

**Design:** [`docs/design/localslam-quaternion-attitude.md`](../../design/localslam-quaternion-attitude.md)  
**Logs:** [`logs/ctest.log`](logs/ctest.log)

---

## 1. Final verdict

Accepted LocalSLAM quaternion extension (A1–A8) is closed with repository hygiene, focused verification, and a baseline commit that **defaults** `Attitude_representation` to `quaternion`. Euler mathematics, noise parameters, and explicit Euler selection are preserved. Full LocalSLAM CTest **47/47 PASS**. Large runtime artifacts remain gitignored. No push.

| Gate | Result |
|------|--------|
| Cumulative A1–A8 implementation retained | PASS |
| Quaternion production default | PASS |
| Explicit Euler still operational | PASS |
| Legacy differential configs force Euler | PASS |
| Unsupported quat prediction rejected | PASS |
| External Robotstate / odom compatibility | PASS |
| Design + README finalized | PASS |
| Evidence retained; 17 GB experiment trees excluded | PASS |
| CTest 47/47 | PASS |
| Baseline commit (no push) | PASS |

---

## 2. Initial repository status

| Item | Value |
|------|-------|
| HEAD before close | `31b3721` (Euler Jacobian baseline) |
| Working tree | Uncommitted A2–A8 quaternion sources + A8 evidence |
| NAM / VMT / GlobalSLAM | Unchanged |

---

## 3. Cumulative implementation summary

- Common quaternion math; LocalSLAM quat prediction, attitude, visual, feature init, system init Modes 0/1/2, ingress, public odometry.
- Operational dispatch (A7b) with readiness gate open; Robotstate Euler publication boundary; diagnostic physical Euler; config rejection for quat + legacy predictors (A8).
- Earth aerial comparative validation QUAD/FW × Euler/Quat (A8).
- **CLOSE amendment:** default `Attitude_representation` → `quaternion` in `parameters` declare/default, package + UAV YAMLs; legacy `mobile`/`omni` set `euler`; Euler overlay retained as opt-in.

---

## 4. Final repository hygiene actions

- `.gitignore`: track `docs/evidence/lslam-quat-*/` compact evidence; keep `/docs/evidence/*` otherwise ignored; exclude bags/events/datasets/`__pycache__` under quat trees.
- Confirmed `artifacts/experiments/lslam-quat-a8/` (~17 GB) remains ignored.
- Excluded `__pycache__` from staging.
- No permanent deletion of experimental recordings.

---

## 5. Configuration compatibility verification

| Case | Expected | Verified |
|------|----------|----------|
| Omit / default | quaternion | `parameters{}` + `QuatCloseDefault.OmitSelectsQuaternionWithNoiseDriven` |
| Explicit quaternion + `noise_driven` | OK | tests + UAV YAML |
| Explicit euler + `noise_driven` | OK | `QuatCloseDefault.ExplicitEulerStillSupported` + Euler regression suite |
| Default quat + `differential_robot` | reject | `PredictionConfig.DefaultQuaternionRejectsLegacyPredictWithoutExplicitEuler` |
| `mobile_params` / `omni_params` | explicit euler | YAML updated |
| No silent fallback | unknown → throw | A2 invalid-value tests |

Focused default-configuration startup verification via unit tests (no new Webots campaign; A8 already validated both representations).

---

## 6. Build and regression results

| Item | Result |
|------|--------|
| `colcon build --packages-select localslam` | OK |
| `colcon test --packages-select localslam` | **47/47 PASS** |
| OPT-A1/A4 + QUAT-A2…A8 + config/time/odometry tests | Included |

---

## 7. A8 operational validation summary

| Aircraft | Euler XY / 3D | Quat XY / 3D | Notes |
|----------|---------------|--------------|-------|
| Multirotor | 2.76 / 3.64 m | 3.02 / 3.68 m | Comparable |
| Fixed-wing | 10.04 / 10.11 m | 9.90 / 10.00 m | Historical ~10 m XY both |

Attitude RMSE ~0.05° (MC) / ~0.14° (FW) after matched conventions. Vis latency +~0.2 ms median for quaternion. Details: [`../lslam-quat-a8/REPORT.md`](../lslam-quat-a8/REPORT.md).

---

## 8. Preserved modeling assumptions

- Euler estimator mathematics retained and selectable.
- Motion / measurement / process-noise models unchanged.
- Estimator noise and initialization parameters not retuned.
- Feature matching, gating, landmark policies unchanged.
- NAM / VMT / GlobalSLAM production sources unchanged.
- No Joseph covariance updates.

---

## 9. Known limitations and deferred investigations

- A8 live-sim (not bit-identical replay) comparison.
- FW ~10 m horizontal RMSE historical for both representations.
- Incomplete estimator-wide stage timing CSV fields.
- Radial-null / full PSD primarily via regression tests.
- No statistical superiority claim for either representation.
- Plot2 FW glyph still quadrotor schematic (display only).

---

## 10. Staged file inventory and size summary

Staged categories (approximate):

| Category | Contents |
|----------|----------|
| Production LocalSLAM + common quat math | `src/localslam/**`, `src/common/Transforms/quaternion_math.*` |
| Config | UAV YAMLs (quaternion), mobile/omni (euler), euler overlay, package params |
| Tests | QUAT A2–A8 + explicit Euler on former default-dependent tests |
| Docs | design, README, docs/README, `.gitignore` |
| Evidence | `docs/evidence/lslam-quat-{a1…a8,close}/` reports, tables, plots, screenshots, harness (~3 MB class) |

Excluded: `artifacts/experiments/**`, bags, events.jsonl, build/install/log trees.

Commit message (amendment):

`Add quaternion attitude estimation as the LocalSLAM default`
