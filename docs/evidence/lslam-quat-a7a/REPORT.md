# LSLAM-QUAT-A7a — Quaternion system initialization and attitude ingress

**Slice:** LSLAM-QUAT-A7a  
**Module:** LocalSLAM  
**Predecessor:** LSLAM-QUAT-A6 (PASS)  
**Euler baseline:** `31b3721d13af01cd352a6c636f6fdd58e2da123a`  
**Date:** 2026-12-24  
**Verdict:** **PASS**  
**Recommendation:** **GO** for LSLAM-QUAT-A7b (operational dispatch / interfaces / gate), gate remains closed  

**Design:** [`docs/design/localslam-quaternion-attitude.md`](../../design/localslam-quaternion-attitude.md)  
**Tables:** [`tables/`](tables/)  
**Logs:** [`logs/`](logs/)

Operational quaternion mode **disabled**. No commit/push.

---

## 1. Executive summary and verdict

Quaternion-native attitude ingress (ROS → \(D\)-map → nav→body WXYZ), Modes 0/1/2 quaternion initialization with preserved LocalSLAM policies, left-composition historical attitude/ω kernel, and NAM-adapted initial \(P_{qq}\) are implemented and verified in isolated harnesses. Euler paths unchanged; gate closed.

| Gate | Result |
|------|--------|
| Init policy inventory (Modes 0/1/2) | PASS |
| Quat-native ingress vs Euler / D-map | PASS |
| Yaw-home right-compose convention | PASS |
| Mode 0 / 1 / 2 quat init | PASS |
| Historical ω / sign invariance | PASS |
| \(P_{qq}\) FD + radial null | PASS (\(\\sim6\\times10^{-10}\)) |
| Init → A3–A6 component chain | PASS |
| Full LocalSLAM suite | **45/45 PASS** |
| Gate closed; NAM/VMT/GlobalSLAM untouched | PASS |

**Verdict: PASS.**

---

## 2. Initial repository status

| Item | Value |
|------|-------|
| HEAD | `31b3721` |
| Pre-existing WT | A2–A6 uncommitted |
| This slice | Ingress + Modes 0/1/2 init + \(P_{qq}\) + hist kernel + tests + docs |
| NAM/VMT/GlobalSLAM | **0** files |

See `logs/initial_status.txt`.

---

## 3. Existing initialization policy inventory

Source-derived (not historical docs alone). Summary: `tables/mode_inventory.csv`.

### Mode 0 — Legacy instant

- Trigger: first attitude (if `Attitude_update`) or any datatype otherwise via `system_init` → `init_euler_system_statet`.
- State attitude: `Robot_init_roll/pitch/yaw` (not the measurement attitude).
- `yaw_at_home = dat.att.yaw` (wrapped); relative yaw in later ATT updates.
- Position: `Robot_init_xyz`; \(\omega=v=0\).
- \(P=\mathrm{diag}(p_{\mathrm{ini}})\) with att vars `0.01` on Euler indices 1–3; unused slot 0 has variance 0.
- Timestamp latch when timestamp-driven prediction enabled.

### Mode 1 — Historical attitude (C1)

- `try_historical_c1_system_init` → Euler `estimate_orientation_at_t0` (unwrap + weighted regression / single fallback).
- Window / min samples / age / coverage from `Initialization_*` parameters.
- `system_init_c1_orientation`: absolute rpy into state; `yaw_at_home=0`; C1 absolute ATT.
- \(v_b = R_{n2r}\,v_{\mathrm{nav}}\) from external XY history (`external_n_to_internal_l`).
- \(\omega\) remains 0 (not seeded from attitude slope).

### Mode 2 — Navigation-aided

- Same C1 attitude/velocity init as Mode 1.
- External XY origin + temporary aiding + cutoff/handover (component / `External_xy_*`).
- XY observation uses A4 shared quat normalize when quaternion session active.

**Representation-independent:** windows, XY aiding, position/velocity non-attitude blocks, landmark indexing, completion criteria.  
**Quaternion-specific:** attitude storage, hist relative Log, \(P_{qq}\), \(v_b=R(q)v_{\mathrm{nav}}\), post-XY normalize.

---

## 4. NAM initialization machinery reuse and adaptations

| NAM piece | LocalSLAM adaptation |
|-----------|----------------------|
| `construct_initial_quaternion_covariance` via \(B=L(q)J_{\mathrm{Exp}}(0)\) (right) | Left: \(B=R_{\mathrm{mult}}(q)J_{\mathrm{Exp}}(0)\); same \(P_{qq}=BR_\theta B^{\top}\) |
| Hist: \(q_i=q_{\mathrm{ref}}\otimes\mathrm{Exp}(\phi_i)\) | Hist: \(q_i=\mathrm{Exp}(\phi_i)\otimes q_{\mathrm{ref}}\); \(\phi=\mathrm{Log}(q_i\otimes q_{\mathrm{ref}}^*)\) |
| \(\omega\) diagnostic only | Same for Mode 1/2 **state** (\(\omega=0\)); kernel reports \(\omega\approx -s\) for verification |
| NAM window config | **Not** transplanted; LS `HistoricalOrientation` windows/fallback policy retained |

NAM / VMT / GlobalSLAM sources were not modified.

---

## 5. Quaternion-native attitude ingress

Implemented in `ekf_quat_ingress.*`:

1. Validate ROS quat (unavailable / nonfinite / near-zero / non-unit per existing `quaternion_usable`).
2. \(R_{F\leftarrow B}\) from ROS WXYZ via `rotation_matrix_body_to_nav`.
3. \(R_{n2r}=D R_{F\leftarrow B}^{\top} D\).
4. Unit WXYZ via Shepperd.

No silent identity substitution. \(\pm q\) equivalent. Euler ingress path untouched.

A4 boundary: `Attitude_quat_nav_to_body_Update_from_quat` (Euler ATT path delegates after DCM→q).

---

## 6. Sensor-frame and yaw-reference verification

| Check | Result |
|-------|--------|
| Ingress vs Euler ATT away from singularity | PASS (\(<10^{-5}\) DCM) |
| Independent \(D\)-map fixture | PASS (\(<10^{-12}\)) |
| Near pitch singularity vs \(D\)-map | PASS |
| Negative: wrong XYZW order / missing \(D\) / transpose | Detected |
| Yaw-home: \(R(r,p,\psi-\psi_h)=R(r,p,\psi)\,R(0,0,-\psi_h)\) | PASS (right multiply) |
| Heading extract \(\mathrm{atan2}(R_{12},R_{11})\) vs AttObs yaw | PASS |

---

## 7. Mode 0 implementation and verification

`system_init_quat_mode0`: Quaternion session lock (gate closed), \(q\) from `Robot_init_*`, `yaw_at_home` from `dat.att.yaw`, \(P\) from `construct_initial_robot_covariance_quat`, shared cam/map reset. Atomic restore on failure.

Euler↔quat: matching \(R_{n2r}\), home yaw, position, \(\omega/v\), non-attitude \(P\) diagonals.

---

## 8. Mode 1 implementation and verification

`system_init_quat_c1(q, east, north)`: C1 absolute \(q\), `yaw_at_home=0`, \(v_b=R(q)v_{\mathrm{nav}}\) after `external_n_to_internal_l`, \(\omega=0\).

Matches Euler `system_init_c1_orientation` body velocity and attitude DCM.

Historical kernel `estimate_historical_attitude_quat` verified separately (constant-rate axes, sign flips, fallback).

---

## 9. Mode 2 implementation and verification

Same C1 init + `Position_xy_update` under quat session: unit norm and radial-null preserved after aiding normalize. XY interface / noise / origin APIs unchanged.

---

## 10. Historical attitude and angular-rate derivations

From \(q(t+\Delta t)=\mathrm{Exp}(-\omega_b\Delta t)\otimes q(t)\):

\[
q_i=\mathrm{Exp}(\phi_i)\otimes q_{\mathrm{ref}},\quad
\phi_i=\mathrm{Log}(q_i\otimes q_{\mathrm{ref}}^*),\quad
\omega_b \approx -s
\]

where \(\phi_i\approx\phi_0+s\tau_i\), \(\tau_i=t_i-t_0\).

| Fixture | Result |
|---------|--------|
| Constant \(\omega\) on each axis + combined | \(\\|\hat\omega-\omega\\|<5\\times10^{-3}\) |
| Alternating \(q/-q\) | Same \(\omega\) |
| Left vs right relative (nontrivial \(q_0\)) | Differ (negative control) |
| Insufficient history | Single-sample fallback; \(\omega=0\) |

---

## 11. Initial quaternion covariance derivation

\(R_\theta=\mathrm{diag}(0.01,0.01,0.01)\) — same numeric Mode-0 Euler attitude variances, interpreted as **local rotational** uncertainty (consistent with A4 \(R_\theta\) reuse), not Euler-coordinate component noise assigned to \(q_w\ldots q_z\).

\[
B=\partial(\mathrm{Exp}(\delta\theta)\otimes q)/\partial\delta\theta\big|_0=R_{\mathrm{mult}}(q)\,J_{\mathrm{Exp}}(0)
\]

No independent 4-component variances; no artificial radial regularization.

---

## 12–13. Numerical / dense covariance verification

| Metric | Value | Tolerance |
|--------|-------|-----------|
| Max abs FD error (\(B\)) | \(6.37\\times10^{-10}\) | \(5\\times10^{-6}\) |
| Max rel FD error | \(1.27\\times10^{-9}\) | \(5\\times10^{-5}\) |
| Dense \(P_{qq}\) vs \(BR_\theta B^{\top}\) | exact (symmetrized) | \(10^{-14}\) |
| Symmetry \(\\|P-P^{\\top}\\|\) | \(<10^{-14}\) | — |
| Min eigenvalue | \(\approx 0\) (rank ≤ 3) | \(\ge -10^{-12}\) |
| \(\\|P_{qq}q\\|\) | \(<10^{-10}\) | — |
| \(q^{\\top}P_{qr}\) (robot non-att) | \(<10^{-12}\) | — |

Attitudes: identity, combined, near singularity, \(-q\), anisotropic \(R_\theta\).

---

## 14. Euler–quaternion physical initialization equivalence

| Mode | Physical attitude \(R\) | \(v_b\) | refs | Notes |
|------|------------------------|--------|------|-------|
| 0 | Match | Match (0) | `yaw_at_home` match | \(P_{qq}\) ≠ Euler att diagonal (expected param. change) |
| 1 | Match | Match | C1 / home 0 | Hist method for \(q\) optional; policy path uses same rpy→q |
| 2 | Match | Match | XY aiding | Normalize after XY |

Coordinate-dependent \(P\) att blocks compared via radial-null / non-att diagonals, not entrywise equality.

---

## 15. Initialization and reset failure handling

- Failed \(q\) / cov construction restores prior \((x,P)\), yaw, C1 flag.
- Re-init on Quaternion-locked session updates home yaw / clears XY & altitude home.
- No stale Euler attitude indices in quat state.

---

## 16. Component-level integration results

Sequence: quat C1 init → A3 predict → A4 from-quat attitude → altitude aux → A6 horizontal feat aug → A5 visual WO-val.

Finite state/cov, \(\\|q\\|=1\), radial null after corrections. Gate still closed.

---

## 17. Euler regression results

Complete LocalSLAM suite: **45/45 PASS** (includes A2–A6 quat tests, OPT-A1/A4, init Mode C1, historical orientation, measurement-time, sensor conversions).

Euler remains default; `Attitude_representation=quaternion` still refused by readiness gate.

---

## 18. Operational readiness gate status

```
kQuaternionEstimationReady == false
```

Production `system_init` / `propagate_physical_interval` remain Euler-only.

---

## 19. Exact files created or modified

### Created

- `src/localslam/src/ekf_quat_ingress.{hpp,cpp}`
- `src/localslam/src/ekf_quat_system_init.{hpp,cpp}`
- `src/localslam/test/test_quat_system_init_a7a.cpp`
- `docs/evidence/lslam-quat-a7a/REPORT.md`
- `docs/evidence/lslam-quat-a7a/tables/mode_inventory.csv`
- `docs/evidence/lslam-quat-a7a/logs/*`

### Modified

- `src/localslam/src/ekf.{hpp,cpp}` — `system_init_quat_*`, test hooks
- `src/localslam/src/ekf_attitude_update.cpp` — `_from_quat` + refactor
- `src/localslam/CMakeLists.txt` — sources + `test_quat_system_init_a7a`
- `docs/design/localslam-quaternion-attitude.md`

### Untouched

- `src/nam`, `src/vmt`, `src/globalslam`
- Euler `init_euler_system_statet` mathematics
- Process / measurement noise parameters
- Legacy `init_quat_system_state` (still quarantined)

---

## 20. Preserved initialization assumptions

- Euler default; three modes; windows / aiding / \(\sigma\) numerics
- 13-element robot state; landmark index 13+
- \(\omega=0\) seed in Mode 1/2 state
- \(v_b=R_{n2r}v_{\mathrm{nav}}\)
- Mode-0 home yaw from ATT measurement, state att from `Robot_init_*`
- OPT-A1/A4 and QUAT-A2–A6 behavior preserved

---

## 21. Remaining limitations and deferred verification obligations

### Deferred to A7b

- Complete measurement-time predict/correct dispatch
- Operational lifecycle; odometry / pose cov / robotstate / diagnostics
- Camera pose, keyframe, map interfaces; Plot2; GlobalSLAM contracts
- Open `kQuaternionEstimationReady`

### Carried from prior slices

- **A4:** full NAM–LS posterior equivalence; per-aux normalize fixtures  
- **A5:** dedicated 1-Point RANSAC / search-cov gating; correction atomicity fixtures  
- **A6:** expanded horizontal/delayed derivative campaigns; repeated aug; invalid-init atomicity  
- **Combined:** longer production call-site sequences before enable

### A7a scope notes

- Production Mode 1 still estimates Euler history then converts; quat-native hist kernel is verified and available for A7b wiring.
- `Ra2b_to_Euler` yaw sign quirk documented; Mode-0 latch continues to use AttObs yaw.

---

## 22. Recommended scope for LSLAM-QUAT-A7b

1. Wire representation-aware measurement-time prediction/correction dispatch (still behind gate until end).
2. Operational lifecycle: init Mode 0/1/2 selection → quat paths; reset consistency.
3. Publish odometry / pose covariance / robotstate with quat layout.
4. Camera / keyframe / map / Plot2 / GlobalSLAM contract verification.
5. Resolve remaining A4–A6 obligations needed for enablement.
6. Flip `kQuaternionEstimationReady` only after the above pass.

---

## Technical summary (acceptance)

1. **Ingress:** ROS XYZW → \(D\)-map → nav→body WXYZ; Euler path unchanged.  
2. **Frames / refs:** \(D\)-map verified; Mode-0 yaw-home right-compose; C1 absolute.  
3. **Modes:** 0 / 1 / 2 quat init test APIs with preserved policies.  
4. **NAM reuse:** left \(P_{qq}\) Jac; left hist Log/Exp; LS windows retained.  
5. **Hist / ω:** constant-rate recovery \(<5\\times10^{-3}\); sign-invariant.  
6. **\(P_{qq}\):** FD \(\\sim6\\times10^{-10}\); radial null; dense match.  
7. **Euler↔quat init:** matching physical \(R\), \(v_b\), refs.  
8. **Reset:** atomic failure restore; re-init clears refs.  
9. **Integration:** init→predict→att→aux→feat→visual PASS.  
10. **Euler regression:** 45/45 PASS.  
11. **Files:** see §19.  
12. **Blockers for enable:** A7b dispatch/interfaces + carried A4–A6 obligations.  
13. **GO** for A7b; **NO-GO** for opening the operational gate in this slice.
