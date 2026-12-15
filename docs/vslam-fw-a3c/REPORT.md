# FW-A3c · Configurable gusts, turbulence and lightweight aircraft response

**PASS · Outcome A.** The canonical 15 m/s R65 rectangle completed both laps under moderate disturbances. It stayed inside the predeclared tracking and modeled validity bounds, and its same-seed replay was byte-identical. Calm and 4 m/s constant-wind native traces matched FW-A3b byte-for-byte. **GO for a compact FW-A3d** focused on any remaining characterization gaps at the intended downstream sampling rates. Reuse this campaign as the disturbed-motion baseline.

## Disturbance configuration and replay

`--disturbance NAME_OR_JSON` selects environmental forcing independently of the aircraft, guidance, mission and geographical environment. Omit it for calm. V1 accepts exactly `version`, `id` and `mean_wind_enu_mps`. The packaged W0/W1/W2/W3, headwind and tailwind retain their FW-A3b semantics. V2 adds required `seed`, `gusts` and `turbulence`. Each gust specifies `id`, `start_time_s`, `peak_enu_mps`, `rise_time_s`, `hold_time_s` and `decay_time_s`. Turbulence specifies `enabled`, `model` (`gauss_markov`), `sigma_enu_mps` and `correlation_time_enu_s`. Wind and gust vectors describe velocity toward the destination in ENU. The mean's up component is zero. Gusts and turbulence can excite all three axes. Rise, decay and correlation times are positive. Start and hold times and sigma are nonnegative. V2 checks types, fields, finiteness and duplicate keys. [Custom profile](custom-disturbance.json)

| Named profile | Mean east (m/s) | Gust peak norm (m/s) | Rise / hold / decay (s) | Sigma E/N/U (m/s) | Correlation E/N/U (s) |
|---|---:|---:|---|---|---|
| `fw-disturbance-light` | 2 | 0.5 | 2 / 0 / 2 | 0.20 / 0.20 / 0.10 | 2 / 2 / 1 |
| `fw-disturbance-moderate` | 4 | 1.0 | 3 / 1 / 3 | 0.45 / 0.45 / 0.22 | 3 / 3 / 1.5 |
| `fw-disturbance-demanding` | 6 | 1.5 | 4 / 1 / 4 | 0.65 / 0.65 / 0.32 | 4 / 4 / 2 |
| `fw-gust-only` | 0 | 1.0 | 2 / 1 / 2 | Disabled | — |
| `fw-turbulence-only` | 0 | — | — | 0.45 / 0.45 / 0.22 | 3 / 3 / 1.5 |

Packaged gusts start at 7 s. Their common direction is 0.8 east and 0.6 up. A gust's normalized rise is `h(s)=0.5(1−cos(πs))` for `0≤s≤1`. It holds at one, decays by the corresponding reversed rise and vanishes at the outer endpoints. Its value and first derivative match at the joins. Overlapping pulses sum vectorially.

The stochastic process starts at simulated time zero on an independent 0.05 s lattice. For each axis, initialize `q[0]=σz₀` and update `q[k+1]=a q[k]+σ sqrt(1−a²) zₖ₊₁`, with `a=exp(−0.05/τ)` and independent standard normal draws. The implementation uses `expm1` for the variance factor and linearly interpolates between immutable nodes. The stationary nodal covariance at lag `j` is `σ²a^|j|`. The interpolation changes off-grid covariance.

The V2 seed is an unsigned 64-bit integer and the named profiles use 42. `--disturbance-seed` takes precedence over the file on V2. SHA-256 derives private axis seeds from the versioned generator tag, the effective seed and the component. The generator uses Python Random Gaussian draws. Read order, logging and rejected steps cannot change the samples. The input digests, effective seed, lattice parameters, resolved forcing, response and guidance policy are recorded in the V2 manifest. Exact replay is demonstrated for identical inputs in this runtime and numeric environment. [Mathematical contract](../contracts/fixed-wing-disturbance-model-v1.md)

## Aircraft response and guidance

For raw fluctuation `f = Σgust + q`, three effective advection states target the ENU components of `f`. The bank bias targets the air-course leftward component multiplied by 6°/(m/s). The flight-path bias targets the upward component multiplied by 3°/(m/s). Given state `x`, target `b`, amplitude `L`, slew `R` and interval `h`, the update is `x′ = x + clip((clip(b, ±L) − x)(1−exp(−h/τ)), ±Rh)`. The translation time constant is 0.65 s, component amplitude 2.5 m/s and slew 2 m/s². The attitude time constant is 0.55 s, with 6° bank and 3° flight-path bias limits and 10°/s slew. The biases enter the existing bounded FW-A1 command and response path. Pose comes from its composed rotation. These settings are uncalibrated engineering assumptions. [Default response](../../src/webot_package/resource/disturbance_responses/fw-response-default.json)

With nominal model air velocity `v_nom`, horizontal mean `m` and filtered effective fluctuation `u`, propagation uses `v_ground = v_nom + m + u`. Reported actual air velocity is `v_ground − (m + f)`. The disabled response substitutes `u=f` and sets the direct rotational biases to zero. Geographical feedback continues to steer the aircraft in the ablation. Position uses the same midpoint ground velocity recorded in the next committed tick. Start, midpoint and endpoint candidates retain nominal FW-A1 guard checks and also check ambient-relative airspeed, flight path, apparent alpha and stall speed with modeled load. The Webots controller commits the state after pose read-back. Native response diagnostics include saturation, apparent sideslip and both air vectors. Common results export actual airspeed on disturbed runs.

Guidance receives the configured mean wind for the existing wind triangle and uses the usual position feedback. Gust and turbulence truth enter propagation and diagnostics. Aircraft authority, guidance gains and protection thresholds retain their existing values.

## Standalone validation

Six focused tests cover pulse shape and superposition, seed and query determinism, stationary statistics, response signs and bounds, zero-forcing parity, midpoint and air/ground closure, invalid-candidate rejection and launcher configuration. Each column below uses 80,002 lattice nodes of a separate statistical test profile.

| ENU axis | Mean (m/s) | Measured / target sigma (m/s) | Measured / target lag-one correlation |
|---|---:|---|---|
| East | 0.00291 | 0.4030 / 0.4000 | 0.7804 / 0.7788 |
| North | −0.00502 | 0.7991 / 0.8000 | 0.9056 / 0.9048 |
| Up | 0.00186 | 0.1993 / 0.2000 | 0.6029 / 0.6065 |

## Webots campaign

The campaign used the audited Earth world and the existing 15 m/s fixed-wing profile at 8 ms. The [predeclared acceptance](ACCEPTANCE.md) set cross-track RMS/max limits of 6/15 m and altitude RMS/max limits of 2/5 m while retaining the 22 m native corridor guard. All nine runs completed. All disturbed samples passed the modeled guards. The largest velocity closure error was below 3 × 10⁻¹⁵ m/s and midpoint displacement residual below 10⁻¹² m across the measured disturbed runs. Reconstructing displacement by trapezoid from exported endpoints gave a maximum residual of 0.000124 m in the disabled case, which samples raw forcing across lattice knots. The committed midpoint check uses the actual integration velocity.

| Experiment | Native evidence | Sim time (s) | Cross-track RMS / max (m) | Altitude RMS / max (m) | Min modeled stall ratio |
|---|---|---:|---|---|---:|
| E0 calm rectangle | Byte-identical to FW-A3b | — | — | — | — |
| E0 W2 rectangle | Byte-identical to FW-A3b | — | — | — | — |
| E1 gust straight | Peak at 9–10 s, decaying response after 12 s | 14.024 | 1.129 / 3.374 | 0.902 / 1.928 | 1.863 |
| E2 light straight | Completed | 14.168 | 0.468 / 0.773 | 0.472 / 0.933 | 1.829 |
| E3 moderate straight | Completed | 14.624 | 1.321 / 2.504 | 1.475 / 3.295 | 1.778 |
| E4 moderate R65 rectangle | Two laps completed | 110.720 | 2.546 / 9.237 | 0.906 / 3.319 | 1.664 |
| E5 moderate R65 replay | Byte-identical to E4 | 110.720 | 2.546 / 9.237 | 0.906 / 3.319 | 1.664 |
| E6 moderate straight, seed 43 | Different forcing and trajectory from E3 | 15.616 | 2.328 / 3.322 | 1.718 / 2.972 | 1.759 |
| E7 moderate straight, response disabled | Forcing exactly equal to E3 on shared ticks | 14.640 | 0.550 / 1.086 | 0.973 / 2.098 | 1.859 |

In the gust run, filtered east advection was 0.586 m/s when the forcing first reached 0.800 m/s at 9 s. At 13 s, one second after the forcing returned to zero, filtered east advection was 0.045 m/s, falling to 0.009 m/s by completion. Peak absolute vertical speed was 0.723 m/s. The moderate rectangle recorded 1,045 ticks with at least one response target or rate limit active. [Isolated gust](isolated-gust.svg) · [Rectangle motion](rectangle-motion.svg)

## Motion and same-seed ablation

These A7 moving-tracking statistics describe the aircraft origin and committed body rotation. Heading spread is circular. Acceleration is derived from ground kinematics. Angular speed is the magnitude of the body angular velocity derived from successive rotations.

| Case | Mean horizontal speed (m/s) | Vertical speed RMS (m/s) | Roll / pitch / heading spread (°) | Body angular speed RMS (°/s) | Horizontal / vertical acceleration RMS (m/s²) |
|---|---:|---:|---|---:|---|
| Calm rectangle | 15.000 | 0.000 | 8.916 / 0.043 / 104.806 | 10.238 | 2.425 / 0.000 |
| Constant rectangle | 14.163 | 0.000 | 9.568 / 0.058 / 91.448 | 10.528 | 2.464 / 0.000 |
| Moderate rectangle | 14.074 | 0.332 | 10.459 / 0.910 / 91.211 | 11.231 | 2.571 / 0.280 |
| Light straight | 14.826 | 0.199 | 1.086 / 0.386 / 1.105 | 1.443 | 0.315 / 0.192 |
| Moderate straight | 14.382 | 0.540 | 3.472 / 1.056 / 3.242 | 4.220 | 0.749 / 0.416 |
| Moderate straight, response disabled | 14.357 | 0.399 | 1.876 / 1.001 / 1.606 | 2.396 | 2.199 / 1.093 |

| Case | 15 Hz p95 translation / rotation (m / °) | 30 Hz | 60 Hz |
|---|---|---|---|
| Calm rectangle | 1.000 / 1.011 | 0.500 / 0.505 | 0.250 / 0.253 |
| Constant rectangle | 1.267 / 1.414 | 0.633 / 0.706 | 0.317 / 0.353 |
| Moderate rectangle | 1.267 / 1.434 | 0.633 / 0.717 | 0.317 / 0.359 |
| Light straight | 0.999 / 0.178 | 0.500 / 0.088 | 0.250 / 0.044 |
| Moderate straight | 0.992 / 0.510 | 0.496 / 0.253 | 0.248 / 0.126 |
| Moderate straight, response disabled | 0.999 / 0.285 | 0.499 / 0.142 | 0.250 / 0.071 |

Turns dominate the rectangle's rotation. The straight same-seed comparison shows how the modeled response adds angular motion while filtering the direct-advection acceleration. It also increases cross-track error for this realization. The light and moderate straight figures show different excitation levels without fitting to the brief's indicative ranges. [Response ablation](response-ablation.svg) · [Machine-readable measurements](runtime-summary.json)

## Reproduce

From the repository root with the usual Webots display available, run the launch commands below. The [execution guide](../guides/unified-mission-execution.md#fixed-wing-gusts-and-turbulence) also gives exact commands for demanding-profile preflight, custom JSON, turbulence-only, explicit response selection and dry-run inspection.

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
export PYTHONPATH="src/webot_package:$PYTHONPATH" PYTHONDONTWRITEBYTECODE=1
o=$(mktemp -d)
r=docs/contracts/examples/earth-rectangle.mission.json
s=docs/vslam-mission-a4c/north-authority.mission.json
p=docs/contracts/examples/fw-forward.profile.json
fly() {
  local name=$1 mission=$2
  shift 2
  python3 -m webot_package.mission_runner --mission "$mission" --profile "$p" \
    --log "$o/$name.jsonl" --mode fast --no-rendering "$@"
}
fly calm "$r"
fly constant "$r" --disturbance fw-wind-w2
fly gust "$s" --disturbance fw-gust-only
fly light "$s" --disturbance fw-disturbance-light
fly moderate "$s" --disturbance fw-disturbance-moderate
fly rectangle "$r" --disturbance fw-disturbance-moderate
fly repeat "$r" --disturbance fw-disturbance-moderate
fly seed43 "$s" --disturbance fw-disturbance-moderate --disturbance-seed 43
fly disabled "$s" --disturbance fw-disturbance-moderate --disturbance-response disabled

for n in calm constant gust light moderate rectangle seed43 disabled; do
  case $n in calm|constant|rectangle) kind=composite ;; *) kind=straight ;; esac
  python3 -m webot_package.mission_results --log "$o/$n.jsonl" \
    --manifest "$o/$n.jsonl.manifest.json" --summary "$o/$n.common.json" \
    --states "$o/$n.states" --intervals "$o/$n.intervals"
  python3 tools/analysis/characterize_mission_motion.py --kind "$kind" \
    --summary "$o/$n.common.json" --states "$o/$n.states" --intervals "$o/$n.intervals" \
    --output "$o/$n.motion.json" --series "$o/$n.series.json"
done
python3 tools/analysis/validate_fixed_wing_disturbance.py "$o" \
  --baseline /tmp/fw-a3b --output "$o/evidence"
```

The comparison directory must contain the FW-A3b `calm-after.jsonl` and `wind-rectangle.jsonl` native baselines. Their original invocation is documented in the [FW-A3b report](../vslam-fw-a3b/REPORT.md).

## Regression and scope

All 234 selected FW-A3b regressions and six new tests passed. The changes are isolated to the fixed-wing branch of the simulation and launcher plus additive offline result handling. The multirotor execution path, mission and geometry schemas, aircraft authority, assets and SLAM observation interfaces retain their established behavior.

Files created or modified in this slice:

- Under `src/webot_package/webot_package/` · `environmental_disturbance.py`, `fixed_wing_disturbance.py`, `fixed_wing_model.py`, `fixed_wing_guidance.py`, `fixed_wing_webots.py`, `mission_runner.py`, `mission_result_adapters.py`, `mission_results.py`.
- Under `src/webot_package/resource/disturbances/` · `fw-disturbance-light.json`, `fw-disturbance-moderate.json`, `fw-disturbance-demanding.json`, `fw-gust-only.json`, `fw-turbulence-only.json`.
- `src/webot_package/resource/disturbance_responses/fw-response-default.json`, `src/webot_package/test/test_fixed_wing_disturbance.py` and `tools/analysis/validate_fixed_wing_disturbance.py`.
- `docs/adr/fixed-wing-wind-and-turbulence.md`, `docs/contracts/fixed-wing-disturbance-model-v1.md`, `docs/contracts/aerial-experiment-result-v1.md` and `docs/guides/unified-mission-execution.md`.
- This directory · `REPORT.md`, `ACCEPTANCE.md`, `custom-disturbance.json`, `runtime-summary.json`, `isolated-gust.svg`, `response-ablation.svg` and `rectangle-motion.svg`.

The disturbance is a time-only, spatially uniform experimental forcing. Gaussian excursions can exceed the modeled envelope and cause an explicit failure. The demanding R65 check was limited to preflight, where the existing mean-wind bank screen rejected the combination. Hardware calibration, aerodynamic loads, camera and AHRS observations, and estimator performance remain outside the evidence. The decision gate covers reusable forcing, coherent simulated aircraft motion and representative mission feasibility within this reduced model.
