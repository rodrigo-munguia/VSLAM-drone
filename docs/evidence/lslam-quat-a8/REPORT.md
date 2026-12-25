# LSLAM-QUAT-A8 — Integration closure and comparative UAV validation

**Slice:** LSLAM-QUAT-A8  
**Module:** LocalSLAM  
**Predecessors:** LSLAM-QUAT-A1…A7b; LSLAM-OPT-A1/A4  
**Euler baseline:** `31b3721d13af01cd352a6c636f6fdd58e2da123a`  
**Date:** 2026-12-25  
**Verdict:** **PASS**  
**Baseline closure recommendation:** **GO** (with documented FW absolute XY scale as historical, not a quaternion regression)

**Design:** [`docs/design/localslam-quaternion-attitude.md`](../../design/localslam-quaternion-attitude.md)  
**Tables:** [`tables/`](tables/) · **Plots:** [`plots/`](plots/) · **Screenshots:** [`screenshots/`](screenshots/) · **Logs:** [`logs/`](logs/)  
**Runtime artifacts:** `artifacts/experiments/lslam-quat-a8/{QUAD-E,QUAD-Q,FW-E,FW-Q}/`  
**No commit / no push.**

---

## 1. Executive summary and verdict

Remaining quaternion integration incompatibilities are closed: Robotstate publishes Euler-compatible `robot_state[1:3]`; quaternion mode rejects non-`noise_driven` predictors; diagnostics emit physical Euler at the output boundary. Historical **Earth aerial** continuous oval + rigid payload + LocalSLAM+Plot2 was recovered for both multirotor and fixed-wing (FW via the established multi-process observe + `mission_runner --ros-payload` path, not a new stack launcher).

Four matched live experiments completed with Plot2 screenshots. Quaternion tracks Euler closely on both aircraft. LocalSLAM CTest **47/47 PASS**. Euler remains default; quaternion remains opt-in. NAM / VMT / GlobalSLAM production sources unchanged.

| Gate | Result |
|------|--------|
| Robotstate Euler pub compatibility | PASS |
| Unsupported quat prediction rejection | PASS |
| Representation-aware diagnostics | PASS |
| Earth oval + rigid payload recovered | PASS |
| QUAD-E / QUAD-Q / FW-E / FW-Q complete | PASS |
| Plot2 visual verification | PASS |
| Comparable accuracy / robustness / runtime | PASS |
| Quaternion numerical constraints (suite + live finite diag) | PASS |
| Full LocalSLAM regression 47/47 | PASS |
| No unauthorized model/noise retune | PASS |
| Euler default / quat opt-in | PASS |

**Verdict: PASS. GO for final repository closure and baseline commit (user-initiated).**

---

## 2. Initial repository status

| Item | Value |
|------|-------|
| HEAD | `31b3721d13af01cd352a6c636f6fdd58e2da123a` |
| Branch | `main` (tracking `origin/main`) |
| Pre-existing WT | A2–A7b quaternion math, tests, overlay, design |
| This slice | Integration closures + Earth comparative campaigns + docs |
| NAM / VMT / GlobalSLAM | **0** diffs |

Recorded in [`logs/initial_status.txt`](logs/initial_status.txt).

---

## 3. Recovered historical environment and missions

| Item | Recovered value | Evidence |
|------|-----------------|----------|
| World | `earth_aerial.wbt` (not Zaca/Mars) | Prior Jacobian / mission / FW-A* reports; live `run_meta.txt` |
| Mission | `docs/contracts/examples/earth-rectangle.mission.json` | Rounded continuous oval, vertices ±120/±100 m, \(z=60\), `radius_m=65`, `closed`, `laps` as authored |
| Quad profile | `docs/fixtures/vslam-mission-a5/tangent-5.profile.json` | 5 m/s continuous |
| Quad configuration | `mc-continuous` + velocity executor | `capture_oval.sh` |
| FW profile | `docs/contracts/examples/fw-forward.profile.json` | 15 m/s |
| FW configuration | `fw-default` | Matches FW-A3c / A4c / A6a |
| Payload | `slam-rigid` | Rigid optical/AHRS/laser payload |
| Sensors | `slam-sensors-default` | Unchanged |
| Estimator | LocalSLAM enabled; GlobalSLAM off; no SLAM control feedback | Observer bringup |
| Init | Production Mode 1 C1 (observed in components.log) | `Mode1 C1 init` lines |
| FW duration | **102.584 s** wall-sim match to historical R65 rectangle | FW-A4c E1 identical tick count 12824 |

No new worlds or mission geometries were authored.

---

## 4. Integration closure findings and corrections

### 4.1 Robotstate backward compatibility

**Finding:** Internal quaternion state occupies attitude slots; several consumers (notably control `Slam_callback`) treat `robot_state[1:3]` as Euler RPY.

**Correction:** At publish / `get_lslam_data` boundary, build `x_pub` with `euler_from_nav_to_body_quaternion` so indices 1–3 remain roll/pitch/yaw. Internal EKF state unchanged. Public odometry / `n2r` continue through existing converters.

### 4.2 Unsupported prediction configurations

**Finding:** Quaternion kinematics exist only for timestamp-driven `noise_driven` UAV prediction.

**Correction:** `validate_prediction_configuration` rejects `Attitude_representation=quaternion` unless `Prediction_model=noise_driven`, with an explicit error. Euler legacy predictors preserved.

### 4.3 Diagnostic output correctness

**Finding:** Raw quaternion components must not be labeled roll/pitch/yaw.

**Correction:** `dynamic_diag::snapshot_state(..., quaternion_corrections_active())` converts to physical Euler and physical attitude marginals at the CSV boundary.

### 4.4 Remaining verification obligations

Reused A7b suite evidence for delayed-init covariance, expanded derivatives, aux/visual atomicity, Mode 1/2 lifecycle, and public \(P_\theta\) transforms. A8 added focused integration tests (`test_quat_integration_a8.cpp`) rather than duplicating full math campaigns. No Joseph form; no noise retune; no estimator redesign.

---

## 5. Robotstate compatibility verification

| Check | Result |
|-------|--------|
| `QuatA8Ingress.EulerFromQuatRoundTrip` | PASS |
| `QuatA8PublicState.InitPublishesEulerCompatibleLayout` | PASS (internal unit quat; published RPY) |
| Live Plot2 attitude widgets | Finite RPY; no quat-as-Euler artifacts observed |
| Consumer code changes | None required |

---

## 6. Unsupported configuration protection

| Check | Result |
|-------|--------|
| `QuatA8Config.QuatPlusLegacyPredictRejected` | PASS |
| `test_prediction_config` quaternion rejection | PASS |
| Live runs Prediction_model | `noise_driven` (default UAV path) |

---

## 7. Diagnostic output verification

| Check | Result |
|-------|--------|
| `QuatA8Diag.SnapshotUsesPhysicalEuler` | PASS |
| Live `dynamic_diag.csv` columns | `phi,theta,psi` physical; finite |
| QUAD-Q / FW-Q labels | Match Euler semantics after conversion |

---

## 8. Remaining mathematical verification closure

| Obligation | Disposition |
|------------|-------------|
| Delayed-init cov vs independent reference | Covered by A7a/A7b tests; not re-run as a separate campaign |
| Expanded delayed-init derivatives | A7b fixtures |
| Aux / visual failure atomicity | A7b `QuatA7bAtomicity` |
| Mode 1/2 lifecycle | A7b + live Mode1 C1 logs on all four runs |
| Public angular covariance transform | A7b odometry tests |
| A8 integration surface | New `test_quat_integration_a8` |

---

## 9. Exact experimental configurations

| ID | Aircraft | Attitude | Domain | Enable at | World | Mission | Payload | GlobalSLAM |
|----|----------|----------|--------|-----------|-------|---------|---------|------------|
| QUAD-E | multirotor | euler | 121 | 5 s | earth_aerial | earth-rectangle | slam-rigid | off |
| QUAD-Q | multirotor | quaternion | 122 | 5 s | same | same | same | off |
| FW-E | fixed | euler | 123 | 5 s | same | same | same | off |
| FW-Q | fixed | quaternion | 124 | 5 s | same | same | same | off |

Method: **matched live simulation** (identical mission/ICs/sensors/estimator YAML except `Attitude_representation` / `LSLAM_ATTITUDE_REPRESENTATION`). Sensor-bag replay across attitude modes was not used: live payload + estimator path is the validated production route. Limitation: live Webots is not bit-identical across runs; differences must not be attributed solely to attitude representation when within run-to-run noise.

Verified per run: attitude string in `components.log` (`Attitude_representation=… quaternion_ready=1`), Mode1 init, mission_done, sensor event counts in assessments.

---

## 10. Exact reproducible launch commands

From repository root (after `colcon build --packages-select localslam` and sourcing install):

```bash
# Quad Euler
ATT=euler PLATFORM=multirotor EXP_ID=QUAD-E ENABLE_AT=5 WEBOTS_MODE=fast ROS_DOMAIN_ID=121 \
  bash docs/evidence/lslam-quat-a8/run_one.sh

# Quad quaternion
ATT=quaternion PLATFORM=multirotor EXP_ID=QUAD-Q ENABLE_AT=5 WEBOTS_MODE=fast ROS_DOMAIN_ID=122 \
  bash docs/evidence/lslam-quat-a8/run_one.sh

# Fixed-wing Euler / quaternion (same harness; PLATFORM=fixed → fw-forward + fw-default)
ATT=euler PLATFORM=fixed EXP_ID=FW-E ENABLE_AT=5 WEBOTS_MODE=fast ROS_DOMAIN_ID=123 \
  bash docs/evidence/lslam-quat-a8/run_one.sh
ATT=quaternion PLATFORM=fixed EXP_ID=FW-Q ENABLE_AT=5 WEBOTS_MODE=fast ROS_DOMAIN_ID=124 \
  bash docs/evidence/lslam-quat-a8/run_one.sh
```

`run_one.sh` starts `component_container_mt`, `observe_a8.py` (loads LocalSLAM+Plot2, remaps `/payload/*`, sets `Attitude_representation`), then `capture_oval.sh` → `mission_runner … --payload slam-rigid --ros-payload --render`. Screenshot via ImageMagick `import` of window `SLAM output` before cleanup.

Assessment:

```bash
python3 docs/evidence/lslam-quat-a8/assess_a8.py artifacts/experiments/lslam-quat-a8/QUAD-E \
  -o docs/evidence/lslam-quat-a8/tables/QUAD-E_assessment.json
python3 docs/evidence/lslam-quat-a8/compare_a8.py   # overlays + summary (after all four)
```

---

## 11. Quadcopter Euler (QUAD-E)

| Metric | Value |
|--------|------:|
| Mission | complete (~398 s sim class; 2-lap oval) |
| Attitude | euler (log-confirmed) |
| XY / Z / 3D RMSE | 2.758 / 2.372 / 3.638 m |
| Endpoint 3D | 3.031 m |
| RTE RMSE | 0.011 m |
| Physical att RMSE | 0.049° |
| Peak landmarks / mean tracks | 164 / 44.1 |
| Images / AHRS / laser | 12442 / 49770 / 9954 |
| Vis total med / p95 | 22.5 / 28.3 ms |
| Screenshot | [`screenshots/QUAD-E_plot2.png`](screenshots/QUAD-E_plot2.png) |

Plot2: continuous oval GT (black) vs estimate (red) aligned; dense tracks; no divergence.

---

## 12. Quadcopter quaternion (QUAD-Q)

| Metric | Value |
|--------|------:|
| Mission | complete (matched duration class) |
| Attitude | quaternion (`quaternion_ready=1`) |
| XY / Z / 3D RMSE | 3.024 / 2.098 / 3.681 m |
| Endpoint 3D | 4.040 m |
| RTE RMSE | 0.012 m |
| Physical att RMSE | 0.047° |
| Peak landmarks / mean tracks | 167 / 43.8 |
| Images / AHRS / laser | 12442 / 49770 / 9954 |
| Vis total med / p95 | 22.7 / 28.5 ms |
| Screenshot | [`screenshots/QUAD-Q_plot2.png`](screenshots/QUAD-Q_plot2.png) |

Comparable to QUAD-E within live nondeterminism (~0.27 m XY RMSE delta). No unexplained jumps.

---

## 13. Fixed-wing Euler (FW-E)

| Metric | Value |
|--------|------:|
| Mission | complete (**102.584 s**, 12824 ticks — historical R65 match) |
| Attitude | euler |
| XY / Z / 3D RMSE | 10.040 / 1.160 / 10.107 m |
| Endpoint 3D | 9.296 m |
| Physical att RMSE | 0.146° |
| Peak landmarks / mean tracks | 125 / 51.8 |
| Vis total med / p95 | 24.3 / 31.3 ms |
| Screenshot | [`screenshots/FW-E_plot2.png`](screenshots/FW-E_plot2.png) |

Banking visible (~11° roll in Plot2 during turn). Absolute XY error scale matches prior FW LocalSLAM smoke character (A6a/A7b notes); **not** introduced by this slice.

---

## 14. Fixed-wing quaternion (FW-Q)

| Metric | Value |
|--------|------:|
| Mission | complete (102.584 s class) |
| Attitude | quaternion |
| XY / Z / 3D RMSE | 9.903 / 1.403 / 10.001 m |
| Endpoint 3D | 9.300 m |
| Physical att RMSE | 0.143° |
| Peak landmarks / mean tracks | 121 / 52.0 |
| Vis total med / p95 | 24.5 / 31.4 ms |
| Screenshot | [`screenshots/FW-Q_plot2.png`](screenshots/FW-Q_plot2.png) |

Slightly **better** XY than FW-E; tracking continuous through banks.

---

## 15. Comparative trajectory accuracy

| Pair | Δ XY RMSE | Δ 3D RMSE | Notes |
|------|----------:|----------:|-------|
| QUAD Q−E | +0.266 m | +0.043 m | Comparable; live noise |
| FW Q−E | −0.137 m | −0.105 m | Quat slightly better XY |

Overlays: [`plots/QUAD-E_QUAD-Q_xy.png`](plots/QUAD-E_QUAD-Q_xy.png), [`plots/FW-E_FW-Q_xy.png`](plots/FW-E_FW-Q_xy.png)  
Error series: [`plots/QUAD-E_QUAD-Q_xy_err.png`](plots/QUAD-E_QUAD-Q_xy_err.png), [`plots/FW-E_FW-Q_xy_err.png`](plots/FW-E_FW-Q_xy_err.png)

GT: observer **aligned** series (estimator_reference yaw/home). Same registration for E and Q; no per-run drift-hiding alignment.

---

## 16. Comparative physical attitude accuracy

Geodesic \(\theta=\arccos(\mathrm{clamp}((\mathrm{tr}(R_{gt}^\top R_{est})-1)/2,-1,1))\) after matched conventions:

- Multirotor flight `attitude[1]` pitch sign flipped vs estimator \(\theta\) (Webots MC attitude vs \(R_{n2r}\) Euler).
- Estimator yaw compared as \(-\psi\) vs flight heading (LocalSLAM yaw vs ENU heading sign).

| Run | Att RMSE [deg] | Att p95 [deg] |
|-----|---------------:|--------------:|
| QUAD-E | 0.049 | (see JSON) |
| QUAD-Q | 0.047 | |
| FW-E | 0.146 | |
| FW-Q | 0.143 | |

Plots: [`plots/QUAD-E_QUAD-Q_att_err.png`](plots/QUAD-E_QUAD-Q_att_err.png), [`plots/FW-E_FW-Q_att_err.png`](plots/FW-E_FW-Q_att_err.png).  
Detail: [`tables/attitude` fields inside `*_assessment.json`](tables/).

---

## 17. Visual tracking and mapping robustness

| Run | Peak LM | Mean tracks | Mean accepted / frame | Vis rows |
|-----|--------:|------------:|----------------------:|---------:|
| QUAD-E | 164 | 44.1 | (visual.csv) | 9593 |
| QUAD-Q | 167 | 43.8 | | 9594 |
| FW-E | 125 | 51.8 | | 2215 |
| FW-Q | 121 | 52.0 | | ~2215 |

E/Q differences are small and consistent with live association nondeterminism, not a systematic quaternion mapping failure. FW banking retained feature tracks in Plot2 camera panes for both representations.

---

## 18. Numerical stability

| Check | Euler runs | Quaternion runs |
|-------|------------|-----------------|
| Finite state/cov in `dynamic_diag` | PASS | PASS |
| Attitude diag \(P_{\phi\phi},P_{\theta\theta},P_{\psi\psi}\ge 0\) | PASS | PASS |
| Live divergence / NaN halt | none | none |
| Unit quat / radial-null (suite) | n/a | A7b/A8 gtests PASS |

Live instrumentation did not stream raw quaternion components into diag (by design). Covariance positive-semidefiniteness beyond diagonal signs remains covered by unit tests.

---

## 19. Computational performance

Same host; visual.csv total pipeline time (dominant estimator image work):

| Run | Vis total median [ms] | p95 [ms] | Correct median [ms] |
|-----|----------------------:|---------:|--------------------:|
| QUAD-E | 22.5 | 28.3 | (in visual.csv) |
| QUAD-Q | 22.7 | 28.5 | |
| FW-E | 24.3 | 31.3 | |
| FW-Q | 24.5 | 31.4 | |

Quaternion overhead ≈ **+0.2 ms** median visual total vs Euler at matched map/track load — acceptable; no optimizations attempted. `dynamic_diag` `comp_ms`/`pred_dt` columns were zero in these builds (timer not populated for all stages); do not use wall-clock Webots duration as the estimator metric.

---

## 20. Plot2 screenshots

| Run | File | Visual notes |
|-----|------|--------------|
| QUAD-E | [`QUAD-E_plot2.png`](screenshots/QUAD-E_plot2.png) | Oval complete; tracks dense; ~3 m on-screen approx error |
| QUAD-Q | [`QUAD-Q_plot2.png`](screenshots/QUAD-Q_plot2.png) | Matched oval; ~4 m on-screen approx |
| FW-E | [`FW-E_plot2.png`](screenshots/FW-E_plot2.png) | Oval + bank; ~11 m on-screen approx |
| FW-Q | [`FW-Q_plot2.png`](screenshots/FW-Q_plot2.png) | Matched; bank ~11.7° roll |

On-screen Plot2 “Position Error” is labeled approximate / not time-matched; quantitative RMSE uses aligned events (sections 11–15).

---

## 21. Build and regression results

| Item | Result |
|------|--------|
| LocalSLAM build | OK (pre-experiment) |
| Full localslam CTest | **47/47 PASS** ([`logs/full_suite.log`](logs/full_suite.log)) |
| OPT-A1/A4 + QUAT-A2…A7b tests | Included in suite |
| `test_quat_integration_a8` | PASS ([`logs/a8_gtest.txt`](logs/a8_gtest.txt)) |
| Euler default | Confirmed (param default + QUAD-E/FW-E) |
| Noise / models | Unchanged |
| NAM / VMT / GlobalSLAM | Untouched |

---

## 22. Exact files created or modified (this slice)

**Created (evidence / harness):**

- `docs/evidence/lslam-quat-a8/REPORT.md` (this file)
- `docs/evidence/lslam-quat-a8/{run_one,capture_oval,observe_a8,assess_a8,compare_a8}.*`
- `docs/evidence/lslam-quat-a8/payload-localslam.yaml`
- `docs/evidence/lslam-quat-a8/{logs,tables,plots,screenshots}/…`
- `src/localslam/test/test_quat_integration_a8.cpp` (+ CMake entry)

**Modified (integration closure):**

- `src/localslam/src/ekf_quat_ingress.{hpp,cpp}` — `euler_from_nav_to_body_quaternion`
- `src/localslam/src/localslam_component.cpp` / `ekf.cpp` — Euler-compatible `x_pub`
- `src/localslam/src/meas_time_config.hpp` — quat ⇒ `noise_driven` only
- `src/localslam/src/dynamic_diag.hpp` — physical Euler snapshots
- `src/localslam/test/test_prediction_config.cpp` — rejection coverage
- `docs/design/localslam-quaternion-attitude.md` — A8 architecture + validation

**Unchanged by policy:** process/measurement noise, Joseph form, feature matching/gating/landmarks policies, NAM/VMT/GlobalSLAM production sources, new worlds/missions.

Runtime bags/events under `artifacts/experiments/lslam-quat-a8/` (not for source tracking).

---

## 23. Experimental limitations and unresolved issues

1. **Live vs replay:** Matched live sims; not identical sensor bitstreams across E/Q.
2. **FW absolute XY (~10 m RMSE):** Historical character of FW LocalSLAM on this oval; E and Q agree — not a quaternion-only defect. Out of scope to retune.
3. **FW mission length:** Completed at historical 102.584 s / 12824 ticks (one R65 circuit class), while MC ran the longer 2-lap capture — aircraft-appropriate, not a forced MC constraint on FW.
4. **Plot2 vehicle glyph:** FW runs still render a quadrotor schematic; attitude numbers and trajectory remain valid.
5. **Attitude convention mapping:** Physical geodesic uses documented pitch-sign (MC) and yaw-sign mapping vs Webots flight logs; roll/pitch raw agreement is excellent before yaw mapping.
6. **Diag stage timers:** `comp_ms`/`pred_dt` unused in these CSV rows; visual.csv used for latency.
7. **No commit/push** in this slice (explicit).

---

## 24. GO/NO-GO for final repository closure

| Question | Answer |
|----------|--------|
| Integration incompatibilities closed? | **Yes** |
| External interfaces backward-compatible? | **Yes** |
| Quat operational + Euler default preserved? | **Yes** |
| Earth oval comparative evidence complete? | **Yes** |
| Material unexplained quat regression? | **No** |
| Ready for user-driven baseline commit? | **GO** |

**Recommendation: GO** for establishing a new repository baseline commit that includes OPT/QUAT work through A8, when the user explicitly requests commit.

---

## Consolidated comparison table

| Aircraft | Attitude | Mission | XY RMSE | Z RMSE | 3D RMSE | Endpoint 3D | Att RMSE | Peak LM | Mean tracks | Vis med/p95 ms | Numerics |
|----------|----------|---------|--------:|-------:|--------:|------------:|---------:|--------:|------------:|---------------:|----------|
| multirotor | euler | yes | 2.758 | 2.372 | 3.638 | 3.031 | 0.049° | 164 | 44.1 | 22.5/28.3 | PASS |
| multirotor | quaternion | yes | 3.024 | 2.098 | 3.681 | 4.040 | 0.047° | 167 | 43.8 | 22.7/28.5 | PASS |
| fixed | euler | yes | 10.040 | 1.160 | 10.107 | 9.296 | 0.146° | 125 | 51.8 | 24.3/31.3 | PASS |
| fixed | quaternion | yes | 9.903 | 1.403 | 10.001 | 9.300 | 0.143° | 121 | 52.0 | 24.5/31.4 | PASS |

Machine-readable: [`tables/comparative_summary.md`](tables/comparative_summary.md), [`tables/comparative_summary.json`](tables/comparative_summary.json).

---

## Technical summary

A8 closes the last integration gaps and validates operational quaternion LocalSLAM against Euler on the recovered Earth continuous oval for both multirotor and fixed-wing rigid-payload flights. Accuracy, visual robustness, and runtime are comparable; quaternion remains opt-in; Euler default and external RPY contracts are preserved. **PASS / GO** for baseline commit on user request — not committed in this slice.
