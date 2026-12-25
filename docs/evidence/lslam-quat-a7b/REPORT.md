# LSLAM-QUAT-A7b — Complete operational integration and readiness gate activation

**Slice:** LSLAM-QUAT-A7b  
**Module:** LocalSLAM  
**Predecessor:** LSLAM-QUAT-A7a (PASS)  
**Euler baseline:** `31b3721d13af01cd352a6c636f6fdd58e2da123a`  
**Date:** 2026-12-25  
**Verdict:** **PASS**  
**Recommendation:** **GO** for LSLAM-QUAT-A8a (manual Webots smoke; primary: Mavic)

**Design:** [`docs/design/localslam-quaternion-attitude.md`](../../design/localslam-quaternion-attitude.md)  
**Call-site matrix:** [`tables/call_site_matrix.csv`](tables/call_site_matrix.csv)  
**Readiness matrix:** [`tables/readiness_matrix.csv`](tables/readiness_matrix.csv)  
**Smoke commands:** [`SMOKE_COMMANDS.md`](SMOKE_COMMANDS.md)  
**Logs:** [`logs/`](logs/)

Operational quaternion mode **enabled** (`kQuaternionEstimationReady=true`). Euler remains default. No commit/push. No Webots execution in this slice.

---

## 1. Executive summary and verdict

A3–A7a mathematics are wired into the production LocalSLAM execution pipeline: representation session lock, Mode 0/1/2 initialization (including quaternion-native historical Mode 1), measurement-time prediction, attitude/auxiliary/visual/feature paths, lifecycle, and public odometry with angular covariance transformation. Deferred A4–A6 verification fixtures and a production-level combined sequence pass. Full LocalSLAM CTest **46/46 PASS**. Gate opened. Overlay and reproducible smoke commands prepared.

| Gate | Result |
|------|--------|
| Production call-site inventory | PASS |
| Quat-native ingress + hist init | PASS |
| Modes 0/1/2 operational | PASS |
| Measurement-time predict/correct | PASS |
| Visual / feature / mapping | PASS |
| Odometry + public \(P_\theta\) | PASS |
| A4–A6 deferred closures | PASS |
| Combined production sequence | PASS |
| Euler suite 46/46 | PASS |
| Gate open; Euler default | PASS |
| NAM/VMT/GlobalSLAM untouched | PASS |

**Verdict: PASS.**

---

## 2. Initial repository status

| Item | Value |
|------|-------|
| HEAD | `31b3721` |
| Pre-existing WT | A2–A7a uncommitted math + tests |
| This slice | Operational dispatch, odom quat, gate open, A7b tests, overlay, docs |
| NAM/VMT/GlobalSLAM | **0** diffs |

See `logs/initial_status.txt`.

---

## 3. Production call-site inventory

Machine-readable matrix: `tables/call_site_matrix.csv` (38 sites).

Classifications used: Euler-only by design; representation-independent; correctly representation-dispatched; requiring adaptation (none remaining for active UAV paths); inactive legacy (`Attitude_quat_Update`, legacy `init_quat_system_state`, legacy `prediction_quat_noise_driven`).

Key production dispatches: `system_init` / `system_init_c1_orientation`, `propagate_physical_interval`, attitude step (`from_quat` when `has_quat`), aux updates + shared normalize, visual WO_val / With_val / init, `pub_odometry`, `get_lslam_data` / camera pose `Rn2r`.

---

## 4. Operational attitude ingress

IMU callback fills `ATT` Euler fields and optional WXYZ (`has_quat`) via A7a D-map ingress. Production `ekf_step` attitude branch:

- Quaternion session + `has_quat` → yaw-home right-compose (Mode 0) → `Attitude_quat_nav_to_body_Update_from_quat`
- Quaternion session without quat → A4 Euler→Rn2r→q path
- Euler session → `Attitude_euler_Update`

Invalid / non-finite attitude rejected without state mutation (`QuatA7bAtomicity`).

---

## 5. Operational initialization Modes 0/1/2

| Mode | Production path |
|------|-----------------|
| 0 | `system_init` → `system_init_quat_mode0` (Robot_init_*, yaw_at_home from ATT, ω=v=0, \(P_{qq}\)) |
| 1 | Hist buffer quat samples → `estimate_historical_attitude_quat` → `system_init_quat_c1` (ω=0, \(v_b=R(q)v_{\mathrm{nav}}\), C1) |
| 2 | Same C1 quat init + existing external XY aiding / handover; normalize after XY when quat active |

Policies (windows, aiding, completion) unchanged. Legacy `init_quat_system_state` not used.

---

## 6. Historical quaternion initialization

Mode 1 no longer estimates Euler history then converts for quaternion sessions. Component records `has_quat` samples and calls the A7a left-composition kernel. Angular-rate estimate remains diagnostic; state ω stays 0.

---

## 7. Measurement-time prediction dispatch

`propagate_physical_interval` substeps:

- Quat session → `prediction_quat_nav_to_body_noise_driven`
- Else → `prediction_euler_noise_driven`

Preserves `state_time_`, `Pred_dt_max`, `Pred_meas_max_gap_s`, process-noise scaling. No post-predict normalize (Jn in \(F\)). Verified in `QuatA7bDispatch.Mode0InitPredictAttitude` and combined sequence.

---

## 8. Measurement correction integration

Attitude, altitude, external XY, body-frame speed, range-to-base, and visual paths apply `apply_post_correction_quaternion_normalization` once on successful quat-session corrections. Rejected measurements skip normalize. Aux fixture with nonzero q–state cross-covariances: `QuatA7bAux.XySpeedRangeNormalize`.

---

## 9. Visual estimation and feature initialization integration

Production visual match / WO_val / With_val (1-Point RANSAC) / horizontal+delayed init use `quaternion_corrections_active()` for Rn2r and Jac_q. Combined sequence exercises augment + visual WO_val. RANSAC exercised via `test_invoke_visual_with_val` (`QuatA7bA5Deferred`).

---

## 10. Lifecycle and reset verification

Startup validates `Attitude_representation` (unknown rejected; quat refused only if gate closed — gate now open). Session locks at init; no runtime switch. Failed init / correction restores prior state. Re-init clears maps / XY / alt home / refs (A7a + A7b atomicity).

---

## 11. Odometry conversion

`convert_quat_state_to_public_odometry` (linked only into `localslam_component`):

\[
R_{\mathrm{pub}}=D\,R(q)^\top D,\quad
p_{\mathrm{pub}}=D p,\quad
\{v,\omega\}_{\mathrm{pub}}=D\{\cdot\}
\]

Matched Euler↔quat physical pose/twist/orientation: `QuatA7bOdom` (orientation to \(10^{-9}\); pose PSD eig \(>-10^{-9}\)).

---

## 12. Public covariance derivations and numerical verification

Local body angular coords: \(J_{\theta q}=2 E R_{\mathrm{mult}}(q^*) J_n\); public \(J_{\mathrm{pub}}=D R_{r2n} J_{\theta q}\); \(P_\theta=J_{\mathrm{pub}}P_{qq}J_{\mathrm{pub}}^\top\); position–attitude cross blocks transformed consistently; position/twist blocks via congruence \(D\). Quaternion component variances are **not** copied into 3-D angular fields. Symmetry enforced; PSD checked in odom test.

---

## 13. External interface compatibility

| Interface | Behavior |
|-----------|----------|
| `/odometry` | Quat converter; same public frames as Euler |
| `Robotstate_topic` | `robot_state` layout is representation-dependent; publishes n2r quat for consumers |
| LSlam data / keyframes / map | `Rn2r` from \(R(q)\) when quat |
| Plot2 / GlobalSLAM | Consume published messages; **source trees unchanged** |

If a consumer assumes Euler indices 1–3 in raw `robot_state`, it must use published orientation / `Rn2r` instead — contract documented; consumers not modified.

---

## 14. A4 deferred verification closure

| Item | Result |
|------|--------|
| NAM–LS posterior (conj map, \(P_{qq}\), position) | PASS — `LSLAM_QUAT_A7B_NAM_POST_QQ_ERR=0` |
| Aux XY / speed / range + normalize | PASS — `QuatA7bAux` |
| Altitude normalize | Retained from A4 / A7a |

---

## 15. A5 deferred verification closure

| Item | Result |
|------|--------|
| Search cov / Mahalanobis gate smoke | PASS |
| 1-Point RANSAC production path | PASS — `test_invoke_visual_with_val` |
| Correction atomicity (bad ATT) | PASS |

---

## 16. A6 deferred verification closure

| Item | Result |
|------|--------|
| Expanded horizontal init FD smoke (atts × ±q) | PASS — max FD err \(\sim5.7\times10^{-8}\) |
| Repeated augmentation + invalid reject atomicity | PASS |
| Delayed / dense aug references | Retained from A6 suite (still PASS) |

---

## 17. Production-level combined estimation results

`QuatA7bIntegration.CombinedProductionSequence`: Mode0 init → predict → attitude ekf_step → altitude latch+update → horizontal augment → visual WO_val. Checks: finite \((x,P)\), unit quat, radial null on \(P_{qq}\) and q–landmark cross blocks.

---

## 18. Euler baseline regression

Default `Attitude_representation: "euler"`. Full package CTest: **46/46 PASS** (`logs/full_suite.log`). No process/measurement noise retune. Euler predict/correct math paths unchanged when session is Euler.

---

## 19. Build and complete test results

| Suite | Result |
|-------|--------|
| `colcon build --packages-select localslam` | PASS |
| LocalSLAM CTest | **46/46 PASS** |
| A3 prediction | 11/11 |
| A4 attitude | 10/10 |
| A5 visual | 8/8 |
| A6 init | 9/9 |
| A7a system init | 17/17 |
| A7b operational | **11/11** |
| NAM/VMT/GlobalSLAM production sources | unchanged |

Plot2 / GlobalSLAM: source-contract verified (message/`Rn2r` contracts); no consumer rebuild claimed in this slice.

---

## 20. Readiness gate checklist and final status

See `tables/readiness_matrix.csv` — all G01–G18 **PASS**.

`kQuaternionEstimationReady = true`. Config path verified: euler / missing param → Euler; `quaternion` → Quaternion; unknown → throw; no silent fallback; no runtime switch.

---

## 21. Exact files created or modified

### Created (A7b-focused / cumulative quat)

- `config/lslam_quat_a7b_overlay.yaml`
- `src/localslam/src/odometry_conversions_quat.cpp`
- `src/localslam/test/test_quat_operational_a7b.cpp`
- `docs/evidence/lslam-quat-a7b/**`
- Prior A2–A7a sources still uncommitted: `quaternion_math.*`, `attitude_representation.hpp`, `ekf_quat_*.{hpp,cpp}`, related tests

### Modified (A7b production wiring)

- `src/localslam/src/attitude_representation.hpp` — gate **true**
- `src/localslam/src/ekf.{hpp,cpp}` — dispatch, test hooks (`test_quaternion_corrections_active`, speed/range/with_val)
- `src/localslam/src/localslam_component.cpp` — hist quat Mode1, odom/robotstate
- `src/localslam/src/sensors_callbacks.cpp` — `has_quat`
- `src/localslam/src/localslam_types.hpp`, `attitude_history_buffer.hpp`
- `src/localslam/src/odometry_conversions.hpp`
- `src/localslam/CMakeLists.txt`
- `docs/design/localslam-quaternion-attitude.md`
- Prior A3–A6 production files (predict/att/aux/visual/init/Jac) as in WT

### Untouched

- `src/nam`, `src/vmt`, `src/globalslam`
- Default mission YAMLs (overlay only)
- Noise / Joseph / matching / gating policies

---

## 22. Quaternion configuration overlay

`config/lslam_quat_a7b_overlay.yaml`:

```yaml
/lslam:
  ros__parameters:
    Attitude_representation: "quaternion"
```

Merge with `tools/analysis/merge_ros_params_yaml.py` onto an existing params file.

---

## 23. Exact manual smoke-test commands

See [`SMOKE_COMMANDS.md`](SMOKE_COMMANDS.md).

**Quad (LocalSLAM + Plot2 + continuous rect):**

```bash
python3 tools/analysis/merge_ros_params_yaml.py \
  config/quad_params_no_velocity_tfa300l.yaml \
  config/lslam_quat_a7b_overlay.yaml \
  -o artifacts/tmp/quad_params_quat_a7b.yaml

./launch/stacks/webots_quad_laser.sh \
  --world zaca/zaca_aerial.wbt \
  --params-file "$(pwd)/artifacts/tmp/quad_params_quat_a7b.yaml" \
  --viewer plot2 \
  --globalslam false \
  --slam-feedback false \
  --traj-v-max-xy 5.0 \
  --tracker-v-max-xy 5.5 \
  --auto-start-plan true \
  --control-plan "$(pwd)/config/missions/legacy/control_plan_zaca_b1_rectangle_70m_continuous.txt"
```

**Fixed-wing:** no LocalSLAM+Plot2 stack launcher; aircraft-only rectangle at 15 m/s documented in `SMOKE_COMMANDS.md` (A8a FW estimator smoke blocked pending stack).

---

## 24. Remaining limitations and blockers

- Manual Webots / Plot2 visual acceptance **not** run (A8a).
- Fixed-wing LocalSLAM+Plot2+quaternion smoke lacks a first-class `launch/stacks` path.
- Raw `Robotstate.robot_state[0:3]` layout is representation-dependent (publish path provides n2r quat).
- Opt-in `dynamic_diag` snapshots label `x(1:3)` as φθψ; under quaternion they are quat components (not on the estimation path).
- Non-UAV `odometry_vw` / `differential_robot` and the unmigrated wall-clock idle predict remain Euler-oriented by design; UAV production uses timestamp-driven `noise_driven`.
- Continuous Zaca rect is authored at **70 m** AGL (closest continuous fixture); 50 m plan is non-continuous smoke.

---

## 25. GO/NO-GO for LSLAM-QUAT-A8a

**GO** for A8a manual smoke on **Mavic** with the commands above.  
FW LocalSLAM+Plot2 smoke is **out of scope** until a stack bringup exists (aircraft-only command provided for platform reference only).

---

## Technical summary (acceptance)

1. **Operational integration:** Production dispatch for init / predict / correct / visual / init / odom complete; gate open.  
2. **Init modes:** 0/1/2 operational; Mode1 quat-native hist.  
3. **Measurement-time dispatch:** Quat ↔ Euler substep predictors; timing policies preserved.  
4. **Visual / mapping:** Match, WO_val, RANSAC, horizontal augment integrated.  
5. **Odometry / interfaces:** Public \(R_{\mathrm{pub}}\) + \(P_\theta\); Euler publish unchanged; consumers unmodified.  
6. **Deferred A4–A6:** NAM posterior err 0; aux normalize; search/RANSAC; repeated aug — PASS.  
7. **Combined sequence:** PASS.  
8. **Euler regression:** 46/46 PASS.  
9. **Readiness gate:** OPEN; Euler default.  
10. **Files:** §21; overlay `config/lslam_quat_a7b_overlay.yaml`.  
11. **Blockers:** A8a Webots; FW LocalSLAM stack.  
12. **Smoke commands:** §23 / `SMOKE_COMMANDS.md`.  
13. **GO** for LSLAM-QUAT-A8a (quad primary).
