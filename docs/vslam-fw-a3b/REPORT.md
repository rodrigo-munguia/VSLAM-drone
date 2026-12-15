# VSLAM-FW-A3b · Deterministic mean wind

**Outcome A. GO for FW-A3c.** Fixed wing completed the headwind, tailwind, crosswind and two-lap rounded rectangle at the authored 15 m/s airspeed. The 4 m/s east-wind rectangle had **0.935 m cross-track RMS**, **3.296 m maximum error**, zero altitude error and a minimum modeled stall ratio of **1.732**. The 20 m/s R65 orbit with 4 m/s wind was rejected at preflight. The windy rectangle repeated byte-for-byte.

[Acceptance plan](ACCEPTANCE.md) · [Flight metrics](runtime-summary.json) · [Calm and windy motion plots](calm-and-wind.svg) · [Updated architecture ADR](../adr/fixed-wing-wind-and-turbulence.md)

## Configuration and flight implementation

The fixed-wing launchers accept `--disturbance NAME_OR_JSON` independently of geography, aircraft configuration and profile. Named W0–W3 files select 0, 2, 4 or 6 m/s toward ENU east. Two separate files select northbound 4 m/s headwind and tailwind. A V1 file has exactly `version`, `id` and `mean_wind_enu_mps` keys. Nonfinite components, vertical wind, unsupported fields and non-fixed-wing executors are rejected. The native launcher stages the exact disturbance bytes. The unified manifest retains the source path, SHA-256, ID and resolved vector. Explicit W0 has manifest provenance and the same native trace as disabled wind.

FW-A1 retains true airspeed, air course, flight-path angle and its existing load and attitude equations. The explicit-midpoint position update uses the sum of air-relative velocity and constant wind at both stages, and the committed snapshot exposes that same ground velocity. Zero wind returns the original velocity tuple. The orientation is unchanged by the position-velocity addition. Windy native ticks expose ENU air-relative velocity, the environmental vector, horizontal ground speed and signed crab alongside existing ground velocity, attitude, bank and stall diagnostics. The normalized states retain their committed geographical pose and ground motion semantics and optionally carry the wind observation and guidance reference.

At entry a wind-triangle inverse supplies air course and trim bank without changing the authored entry position. With available horizontal airspeed `U`, cross-track wind `w_n` and along-track wind `w_t`, the forward-air component is `c=sqrt(U²−w_n²)` and ground speed is `G=w_t+c`. Crab is `atan2(−w_n,c)`. Geographical pursuit still determines the desired ground bearing and pursuit curvature. The windy branch checks the inverse for that bearing, logs desired air course, and converts the pursuit curvature to air-course rate with the local wind Jacobian `ψ̇=κ G²/c`. At steady level, the resulting FW-A1 bank is `−atan(κ G²/(g cos(crab)))`. Pursuit already contains the curved-path demand, so the separately logged projected bank is diagnostic. Guidance has perfect constant simulator wind knowledge. [Mathematical contract](../contracts/fixed-wing-disturbance-model-v1.md)

Wind screening checks the directed tangent endpoints and along-wind and crosswind extrema within each arc against positive progress and the existing bank/stall envelope with its 2° reserve. A3b limits nonzero wind to level routes and wind magnitude below commanded airspeed. Runtime progress uses ground velocity and retains existing geographical gates and corridor checks. The displacement bound and watchdog account for wind, and a singular triangle or loss of forward progress produces an explicit diagnostic. Calm inclined missions retain their existing path.

## Webots evidence

| Condition | Ground-horizontal m/s | Signed crab | Time (sim s) | XTE RMS / max (m) | Min stall ratio |
|---|---:|---:|---:|---:|---:|
| Calm rectangle | 15.000 | 0° | 102.584 | 0.634 / 1.454 | 1.803 |
| Headwind northbound | 11.000 | 0° | 19.096 | 0 / 0 | 1.875 |
| Tailwind northbound | 19.000 | 0° | 11.056 | 0 / 0 | 1.875 |
| East crosswind northbound | 14.456832 | +15.466° | 14.528 | 0 / 0 | 1.875 |
| East wind rectangle | 11.000–19.000 | −15.466° to +15.466° | 108.680 | 0.935 / 3.296 | 1.732 |

All measured windy states preserved 15 m/s airspeed and `v_g = v_a+w` exactly at logged precision. The northbound east-wind case crabs west of north and retains a northbound ground course. The windy rectangle completed two laps with peak bank **31.395°**, versus **22.373°** calm. All measured pose/time and modeled stall checks passed. The R65 20 m/s W2 case required **0.734815 rad** bank versus **0.610865 rad** available before reserve. Dry-run returned exit 2 with no flight log.

The pre-change calm flight used an isolated copy of the same package. All **12,825 post-header records** matched the updated calm flight byte-for-byte. The sole header difference was the absolute environment path; the world hash matched. Updated disabled-wind and explicit-W0 logs matched all **12,826 lines**. Both windy rectangle runs matched all **13,588 lines**, including their diagnostics and terminal record.

Using the A7 analysis on normalized moving-tracking states, 30 Hz aircraft-origin pose-pair p95 changed from **0.500 to 0.633 m** translation and **0.505° to 0.706°** rotation. Absolute body-roll p95 increased from 21.959° to 29.173° and FLU Euler pitch p95 moved from 3.098° to 3.182°. The fixed-wing model is kinematic. These are changes in nominal path motion and heading compensation under constant wind. Gust dynamics, sensor motion and estimator behavior remain outside the evidence.

## Reproduction

Run from repository root with Webots on PATH. Use a fresh output directory.

```bash
export PYTHONPATH="src/webot_package:$PYTHONPATH" PYTHONDONTWRITEBYTECODE=1
o=$(mktemp -d)
r=docs/contracts/examples/earth-rectangle.mission.json
s=docs/vslam-mission-a4c/north-authority.mission.json
p=docs/contracts/examples/fw-forward.profile.json
fly() {
  local name=$1 mission=$2
  shift 2
  python3 -m webot_package.mission_runner --mission "$mission" --profile "$p" \
    --mode fast --no-rendering --log "$o/$name.jsonl" "$@"
}
fly calm-after "$r"
fly explicit-zero "$r" --disturbance fw-wind-w0
fly head "$s" --disturbance fw-wind-head-north
fly tail "$s" --disturbance fw-wind-tail-north
fly cross "$s" --disturbance fw-wind-w2
fly wind-rectangle "$r" --disturbance fw-wind-w2
fly wind-repeat "$r" --disturbance fw-wind-w2
cmp "$o/calm-after.jsonl" "$o/explicit-zero.jsonl"
cmp "$o/wind-rectangle.jsonl" "$o/wind-repeat.jsonl"

python3 -m webot_package.mission_runner --mission docs/vslam-mission-a4a/left65.mission.json \
  --profile docs/vslam-mission-a3b/fw-20.profile.json --disturbance fw-wind-w2 \
  --log "$o/rejected.jsonl" --dry-run

for tag in calm-after wind-rectangle; do
  python3 -m webot_package.mission_results --log "$o/$tag.jsonl" --manifest "$o/$tag.jsonl.manifest.json" \
    --summary "$o/$tag.common.json" --intervals "$o/$tag.intervals" --states "$o/$tag.states"
  python3 tools/analysis/characterize_mission_motion.py --summary "$o/$tag.common.json" \
    --intervals "$o/$tag.intervals" --states "$o/$tag.states" --kind composite \
    --output "$o/$tag.motion.json" --series "$o/$tag.series.json"
done
cp /tmp/fw-a3b/calm-before.jsonl "$o/calm-before.jsonl"
python3 tools/analysis/validate_fixed_wing_wind.py --runs "$o" --output "$o/artifacts"
```

The baseline used the pre-change source copy at `/tmp/fw-a3b/calm-source` as the sole PYTHONPATH and the same calm rectangle command. The dedicated launcher accepts the same mission, profile, log, mode and disturbance arguments.

## Regression, files and roadmap

**234 tests passed**, including the 221 selected A7 regressions and 13 focused tests for vector composition, analytical trim displacement, exact zero, deterministic replay, infeasible triangles, stall semantics, input validity, initialization, turn screening and launch isolation. The infeasible dry-run and compact fixed-wing campaign were the only new runtime checks. No unrelated multirotor flights were repeated.

Added `environmental_wind.py`, six source-tree disturbance resources, `test_fixed_wing_wind.py`, `tools/analysis/validate_fixed_wing_wind.py`, and this report directory. Updated the fixed-wing model, guidance, mission preflight, native launcher, common runner and result adapter/reader, along with the disturbance ADR, two result/design contracts and unified launcher guide.

**Outcome A. GO for FW-A3c.** The next slice combines smooth gusts, seeded correlated forcing and a bounded phenomenological aircraft response. FW-A3d then validates representative disturbed motion against A7. FW-A4 and FW-A5 remain the independent payload and synchronized sensor/ground-truth slices. This slice stopped at constant horizontal mean wind.
