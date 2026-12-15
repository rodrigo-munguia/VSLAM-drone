# VSLAM-FW-A3a · Wind and turbulence architecture investigation

**Outcome A. GO for FW-A3b.** Use constant horizontal ENU wind, air-relative FW-A1 dynamics and a wind-aware extension of the existing geographical guidance. Introduce temporal gusts and seeded correlated turbulence in a later slice, and validate any inertial or attitude response separately. The steady analysis found feasible wind triangles alongside infeasible turn demands. In particular, **15 m/s on R65 with 6 m/s wind fails the existing 2° bank reserve**, and **20 m/s on R65 with 4 m/s wind exceeds its hard bank limit**. R160 provides a wider candidate envelope. No disturbed Webots flights or production changes were made.

[Proposed ADR](../adr/fixed-wing-wind-and-turbulence.md) · [Proposed mathematical contract](../contracts/fixed-wing-disturbance-model-v1.md) · [Literature inventory](REFERENCES.md) · [Screen plot](plots/steady-screen.svg)

## Existing implementation audit

| Layer | Verified behavior | Proposed seam |
|---|---|---|
| FW-A1 state and response | `State` contains position, true airspeed, air course, flight-path angle, bank/rate, alpha and sim time. `_response` computes air-axis rates with a 10–25 m/s command envelope, 35° bank, 45°/s bank rate, ±10° flight path, 20°/s body pitch rate and default 8 m/s stall speed ×1.2 margin. Its position derivative currently equals the air vector and is logged as ground velocity in calm conditions. `_orientation` composes the air-relative pose and `_snapshot` derives heading from the body forward axis. | Keep the response and orientation. Add environmental wind only to geographical propagation, with a clearly derived ground snapshot and a calm compatibility path. [FW-A1 source](../../src/webot_package/webot_package/fixed_wing_model.py) |
| Integrator | `step` performs explicit midpoint, validates start, midpoint and end, and returns a new immutable snapshot. Candidate rejection leaves the input state intact. Short exact-time intervals are supported. | Query the same versioned environmental realization at candidate stages. Commit process state only with the accepted pose. |
| Guidance | `prepare` checks profile and geometry, bank/stall feasibility and grade. `_decide` uses the projected geographical path, ground course, ground-speed preview and pursuit curvature, but transforms the demand with a calm-air bank equation. The logged path curvature feedforward is diagnostic. Actual bank command uses pursuit curvature. Cursor advancement uses directed geographical gates. | Distinguish air and ground courses. Replace the calm curvature-to-bank map in the wind branch using a feasible inverse; combine path feedforward and correction once. Preserve cursor semantics. [Guidance source](../../src/webot_package/webot_package/fixed_wing_guidance.py) |
| Webots and orchestration | Fixed-wing Supervisor commits kinematic pose after model evaluation, verifies read-back and time, and only then advances guidance. Named platform/configuration and audited geographical environment already resolve independently of mission authoring. A6c preserves committed pose and model velocity provenance offline. | Keep one tick owner. Record a separate disturbance input, response selection and visibility policy in future manifests. Preserve existing log bytes when disabled. [Webots adapter](../../src/webot_package/webot_package/fixed_wing_webots.py) · [A6c contract](../contracts/aerial-experiment-result-v1.md) |

The [A7 baseline](../vslam-mission-a7/REPORT.md) validates calm rates and poses at tested conditions, including R65 at 15 and 20 m/s and R160 at 25 m/s. It supplies a comparison trajectory, not disturbance calibration. The existing model has no identified mass/inertia or flight-tested gust moment derivatives for this synthetic aircraft.

## Mean wind and geographical control

Use `v_g=v_a+w` and `ṗ=v_g`. Air course is the azimuth of the air-relative trajectory. Ground course is the azimuth of the summed velocity. Aircraft heading comes from the composed body rotation and can differ from both. For a directed tangent, decompose wind into along-track and left-normal components. With horizontal airspeed `U=V cos γ`, forward air component `c=sqrt(U²−w_n²)`, geographical speed `G=w_t+c`, and crab `atan2(−w_n,c)`, feasibility requires nonsingular crosswind cancellation and positive ground progress. Close to the boundary, reject before the existing preview divides by ground speed. For curved routes, differentiating this triangle yields `ψ̇=κ G²/c` under constant wind and horizontal airspeed. Insert this in FW-A1's air-relative turn relation rather than substituting ground speed for airspeed. Full signed equations and the bounded-incline inverse are in the [contract](../contracts/fixed-wing-disturbance-model-v1.md). [FAA navigation reference](https://www.faa.gov/regulations_policies/handbooks_manuals/aviation/phak)

| Guidance option | Decision |
|---|---|
| Propagate wind and retain ground-path feedback alone | Keep as an ablation. Cheap and useful for very small winds, but following the same pursuit curvature with the calm conversion can under-command the tailwind turn and over-command the upwind case. |
| Explicit inverse with existing ground feedback | Select. Invert the desired local ground track and apply the wind-consistent curvature conversion to the combined path and correction demand. Use the desired crab at entry, preserve ground-course errors and limit the command with the existing envelope. Exact feedforward does not remove the need for feedback or settle-time tests. |
| Wind-aware L1/vector field or identified predictive controller | Defer pending a documented acquisition or convergence defect. Small-loiter/strong-wind variants are relevant literature. Their control law and parameterization would expand the regression surface. [Stastny](https://arxiv.org/abs/1804.04209) · [Nelson et al.](https://doi.org/10.1109/TRO.2007.898976) |

Declare perfect constant-wind knowledge for the initial experiment, selective ground feedback without knowledge for the ablation, and no estimator. A later estimator has different lag, bias and failure modes, and must be validated separately. Log the wind furnished to guidance separately from environmental truth. For nonzero wind on slopes, horizontal and vertical air components must jointly satisfy the authored grade. Start A3b with level paths and horizontal wind to avoid borrowing calm grade limits for an unvalidated inverse. Keep calm incline behavior.

## Analytical feasibility

The isolated [screen script](../../tools/analysis/screen_fixed_wing_wind.py) computes 80 straight and 32 full-circle combinations from audited default source constants. It covers headwind, tailwind, pure crosswind and ±45° oblique along-wind components from the same side. The [straight ledger](straight.csv) and [orbit ledger](orbits.csv) include signed crab, ground speed, extrema of air-course rate, bank, effective load, stall ratio and reserve. On a full circle with wind below airspeed, steady bank magnitude is maximal downwind and minimal upwind. A 3,600-heading grid cross-checks the analytic maximum and estimates the required feedforward bank slew. Actual joins, roll-in/out and pursuit transients require simulation.

At 10 m/s and 6 m/s wind, head/tail ground speeds are 4 and 16 m/s. Pure crosswind gives 8 m/s ground speed and −36.87° crab when wind points left. At 15 m/s and 6 m/s crosswind, speed is 13.75 m/s and crab is −23.58°. Every authored straight screen has positive progress with these nominal inputs. The boundary self-check rejects crosswind equal to available horizontal airspeed and a headwind that zeros along-track ground speed.

| Airspeed / radius | Mean wind | Ground speed range | Peak left bank magnitude | Minimum stall ratio | Screen |
|---|---:|---:|---:|---:|---|
| 10 m/s / R65 | 6 m/s | 4–16 m/s | 21.88° | 1.204 | Fails reserve, stall-based effective bank bound |
| 15 m/s / R65 | 0 m/s | 15–15 m/s | 19.44° | 1.821 | Steady pass |
| 15 m/s / R65 | 4 m/s | 11–19 m/s | 29.52° | 1.749 | Steady pass |
| 15 m/s / R65 | 6 m/s | 9–21 m/s | 34.68° | 1.700 | Fails 2° reserve |
| 20 m/s / R65 | 4 m/s | 16–24 m/s | 42.10° | 2.153 | Exceeds hard bank limit |
| 25 m/s / R65 | 0 m/s | 25–25 m/s | 44.44° | 2.641 | Already outside calm bank limit |
| 15 m/s / R160 | 6 m/s | 9–21 m/s | 15.70° | 1.840 | Steady pass |
| 25 m/s / R160 | 6 m/s | 19–31 m/s | 31.49° | 2.886 | Near reserve boundary |

A hard bank failure or lost stall margin is infeasible under the assumed steady turn. A demand inside the hard bound still fails mission screening when less than the existing 2° reserve remains. “Near” means 2–5° remaining before the hard bound, an analysis label rather than a new preflight threshold. A steady pass is dynamically unverified. The 15 m/s R65 W2 case is a first moderate curved candidate, and the wider R160 is preferable to demanding that a tailwind R65 remain feasible at 20 m/s. Limits on bank rate, pitch rate, load, speed and flight path retain their original semantics.

## Forcing options and response decisions

| Environmental model | Strengths and costs | Selection |
|---|---|---|
| Constant ENU mean | Exact steady triangle, cheap deterministic integration, clear controls for geometry and replay. No short-timescale disturbance excitation. | A3b |
| Slowly varying deterministic wind | Useful for shear or ramp sensitivity. Requires bounded spatial/temporal gradients and reproducible sampling. Ground-path inversion is local. | Defer gradients; deterministic time gusts cover the initial variation case. |
| Raised-cosine finite gust | Continuous onset and recovery with interpretable timing. Low cost, deterministic, independently selectable by ENU axis. Time excitation carries no spatial correlation claim. | A3c |
| Independent first-order Gaussian axes | Closed-form transition, controllable RMS and correlation, low cost, deterministic validation. Missing cross-axis structure, spatial coherence, realistic spectra and calibrated altitude dependence. | A3c temporal baseline |
| Dryden | Rational spectra enable efficient filters with established statistical tests. Full component/rotational and scale conventions are more complex and need site and vehicle assumptions. The filter creates environmental input, not vehicle attitude. | Defer until a spectral comparison needs it. |
| Von Kármán | Represents a different spectral rolloff, with more involved filter approximations and calibration. Field data motivate measuring its fit before adopting its scales. | Defer pending calibration or research need. |

The Dryden comparison is based on Yeager's implementation study and the JSBSim wind code. Published GustAV data give a small-aircraft context for anisotropy and uncertainty in transplanting spectral models. A one-minus-cosine discrete shape is established in transport-category gust studies. This project borrows its smoothness, with a separate temporal convention and engineering magnitudes. [NASA Dryden study](https://ntrs.nasa.gov/citations/19980028448) · [JSBSim wind source](https://github.com/JSBSim-Team/jsbsim/blob/master/src/models/atmosphere/FGWinds.cpp) · [GustAV study](https://doi.org/10.1139/juvs-2017-0029) · [FAA gust circular](https://www.faa.gov/documentLibrary/media/Advisory_Circular/AC_25_341-1.pdf)

A temporal sequence can replay the same forcing at the same nominal times and affords a clean numerical comparison. It cannot reproduce the same eddy at a geographical revisit. A frozen field would require spatial indexing, a declared frame and advection rule, seeded spatial coherence, bounded gradient and terrain/altitude assumptions. Converting `L/U_traversal` into a correlation time assumes approximately frozen structures and known relative traversal speed. It is unsuitable near zero traversal speed or when evolving eddies and heading changes dominate. Defer multi-aircraft/shared-field tests until their spatial requirements are established. [Taylor-hypothesis scale study](https://doi.org/10.1007/s10546-012-9701-1)

| Candidate | Horizontal mean | RMS per horizontal axis / vertical | Correlation time horizontal / vertical | Gust peak, rise/hold/fall | Intended usage |
|---|---:|---:|---:|---|---|
| Light W1 | 2 m/s | 0.20 / 0.10 m/s | 2 / 1 s | 0.50 m/s, 2/0/2 s | Start with straight and R65 at 15 m/s |
| Moderate W2 | 4 m/s | 0.45 / 0.22 m/s | 3 / 1.5 s | 1.00 m/s, 3/1/3 s | R65 at 15 m/s for mean alone; introduce components separately and screen combined cases |
| Demanding W3 | 6 m/s | 0.65 / 0.32 m/s | 4 / 2 s | 1.50 m/s, 4/1/4 s | Stress at 15 m/s on R160; combined realizations remain conditional on envelope |
| Calm W0 | 0 | 0 | disabled | disabled | Exact existing path |

These magnitudes are provisional test inputs rather than wind ratings or turbulence severity classes. The GustAV manuscript's roughly 0.23–0.51 m/s fitted intensities provide context for order of magnitude at its measured sites; W1 spans below them and the largest horizontal stress candidate exceeds those observations. Time constants intentionally probe seconds-scale transients and do not reproduce the study's length-scale fits. Horizontal mean ratios at 15 m/s are 0.13, 0.27 and 0.40. Start with cardinal and oblique directions, one gust axis at a time, and constant altitude-independent amplitudes. Report realized directional variability from mean plus forcing rather than injecting independent direction jitter. Add altitude-dependent intensities only with a justified above-ground datum and dataset. Long Gaussian runs can exceed any nominal magnitude and must retain failure evidence. [GustAV study](https://doi.org/10.1139/juvs-2017-0029)

| Aircraft response | Physical and implementation trade-off | Decision |
|---|---|---|
| Kinematic advection | Mean drift and guidance-induced attitude are interpretable. Adding fluctuating wind directly can impose implausible velocity changes; no direct gust moments. Lowest integration and replay risk. | Initial mean-wind baseline and A3c replay reference only |
| Bounded phenomenological response | Filter the ground response and compute realized air velocity by vector subtraction. Model bandwidth and axis coupling need calibration and stability checks. Can remain small and deterministic. | A3d research candidate. Defer numeric rotational coefficients. |
| Reduced-order aerodynamic derivatives | Can resolve gust-induced speed, alpha and attitude coupling if vehicle inertia, aerodynamic derivatives and control bandwidth are identified across speed. Intermediate integration and validation cost. | Defer pending identification or sufficient reference motion. |
| Full six-degree-of-freedom | Could represent distributed forces and moments with an adequate identified aircraft dataset. Higher dependency, calibration and flight-envelope regression cost. | Do not adopt for the initial research baseline. |

A real airframe's inertial ground velocity is continuous through an idealized wind step. A raw advection model instead immediately changes its kinematic ground velocity. Feeding a consistent filtered correction into ground motion and computing realized air-relative motion once avoids counting the same gust twice. Derivative of kinematic ground velocity is not accelerometer specific force. Body rates and attitude must come from coherent rotations and aircraft-response states, not independent Euler noise. Available evidence justifies the staged model architecture and a bounded response investigation, not a calibrated high-frequency transfer function. [Identified control-augmented dynamics study](https://arxiv.org/abs/1802.02624)

## Replay, envelope and future payload use

Use immutable environmental samples indexed by simulation time, independent of graphics, pacing or whether a stage is rejected. A versioned fixed environmental lattice gives comparable forcing when aircraft integration is refined. Different lattice spacings with the same seed are different realizations. Replay must include initialization, environment/response/guidance settings, sample-key version and relevant hashes. The [design contract](../contracts/fixed-wing-disturbance-model-v1.md) specifies the solver-facing interface and failure semantics.

First validate nominal command bounds and the realized air-relative load envelope separately. A3b retains all hard FW-A1 guards. A3d must explicitly justify any distinction between demanded attitude limits and disturbance-driven physical excursions. No blanket clipping of every perturbed state. Stall-margin breach, nonfinite steps, unreachable course, sustained no progress and excess corridor error require recorded reasons and last-valid pose. Terrain margin and acquisition under tailwind remain dynamic tests, separate from the steady screen.

Use aircraft-origin displacement and relative rotation over A7's 15/30/60 Hz intervals to characterize successive disturbance slices. A7's 15 m/s rectangle curve gave roughly 0.50 m translation p95 and 0.514° relative rotation p95 at 30 Hz. A rigid payload will inherit aircraft motion and may add lever-arm translation. With a stabilized mount the whole camera/AHRS/rangefinder suite remains internally rigid but its aircraft-relative attitude varies. Neither configuration is inferred from aircraft pose. A later comparison should expose the same aircraft and wind truth to both mount cases and compare aircraft vs payload pose once explicit transforms exist. No camera motion, sensor specific forces or SLAM scores are estimated here. [A7 measured baseline](../vslam-mission-a7/REPORT.md)

## Roadmap and acceptance

| Slice | Scope and acceptance |
|---|---|
| FW-A3b | Constant horizontal wind and perfect-knowledge guidance in level flight. Prove exact disabled and explicit-zero parity, signed straight triangle identities, course/heading separation, feasible R65/R160 progression and explicit rejection outside the reserve. Start with analytical trim and compare the feedback-only ablation. Verify calm replay before changing wind. |
| FW-A3c | Smooth bounded deterministic pulses and stationary seeded temporal q. Verify endpoint continuity, exact repeat/rejection invariance, nodal RMS and covariance against prescribed parameters across seeds, and same-path timestep refinement. Report advection-only acceleration limitations separately. |
| FW-A3d | Test the bounded inertial response first in isolation. Require velocity continuity across gust entry, one consistent air/ground decomposition, stable and numerically convergent bounded response, continuous attitude, and explicit realized load/limit diagnostics. Calibrate or bound parameters before adding rotational coupling. |
| FW-A3e | Compare independently selected calm/light/moderate trials on audited geometry and multiple seeds, then compare MISSION-A7 aircraft-origin pose increments by flight phase. Retain prior calm tracking criteria. Declare phase windows and uncertainty before evaluation. |

## Validation and deliverables

Reproduce the steady screen with `PYTHONDONTWRITEBYTECODE=1 python3 tools/analysis/screen_fixed_wing_wind.py --output /tmp/fw-a3a-screen`. The script checks the calm and feasibility-boundary identities, closure of the crosswind triangle and orbit extremum agreement. The screen approximates bank slew on a grid and does not model pursuit convergence or upset recovery. Open issues are calibration of the gust bandwidth and response, altitude dependence and spatial correlation, variable wind guidance, and observability under delayed wind estimates.

Added this report, literature table, `straight.csv`, `orbits.csv` and `plots/steady-screen.svg`, plus the proposed ADR, mathematical contract and isolated screen script. The calm model, guidance, telemetry and simulation sources were left byte-identical to the start of this slice, including existing worktree edits. All 33 focused fixed-wing model, guidance and adapter tests passed. The first collection attempt lacked the source package on the import path. The rerun used `PYTHONPATH=src/webot_package` and did not launch Webots.

**Decision gate Outcome A. GO for FW-A3b only.** The environmental input, guidance information and future aircraft response are independently testable. Later response fidelity is conditional on calibration and validation, and the present verdict authorizes no later implementation.
