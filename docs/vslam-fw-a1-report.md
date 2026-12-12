# VSLAM-FW-A1 — Standalone fixed-wing kinematic model

**Status:** PASS · **GO for FW-A2**  
**Baseline:** [FW-A0 audit and design contract](vslam-fw-a0-audit.md) · [Platform ADR](adr/fixed-wing-webots-platform.md)  
**Evidence:** 12 focused deterministic tests passed from the package source on Python's standard library.

## Executive summary

The model reproduces straight, turning, climbing and descending flight from an airborne state. It bounds speed, wind-axis bank, true body pitch rate and effective loading during command transitions. At 10 m/s it limited a combined climb and bank request while maintaining the configured stall margin. The model is ready for an independent Webots adapter. Platform selection and launch integration remain FW-A2 work.

## Model and configuration

ENU position advances with air-relative velocity because FW-A1 uses zero wind. The model tracks unwrapped air course $\chi_a$, speed $V$, flight-path angle $\gamma$, wind-axis bank $\mu$, bank rate, angle of attack $\alpha$, and simulation time. The FLU-to-ENU attitude is $R_z(\chi_a)R_y(-\gamma)R_x(\mu)R_y(-\alpha)$. The body heading and positive nose-up pitch come from its forward axis. The ground course is the azimuth of the ENU velocity. A positive bank lowers the right wing and decreases ENU air course.

The effective flight-path-normal acceleration is $A=g\cos\gamma+V\dot\gamma$. The model uses load $n=A/(g\cos\mu)$ and air-course rate $-A\tan\mu/(V\cos\gamma)$, with $g=9.80665\,\mathrm{m/s^2}$. In a steady inclined turn, the horizontal radius includes a factor of $\cos\gamma$ relative to the level turn. The state advances by explicit midpoint. Within each stage, the exact composed body pitch is a local integration coordinate for $\alpha$. The model differentiates the forward-axis elevation to allocate pitch-rate authority, advances over the stage's attainable pitch interval, and inverts the composition to recover $\alpha$ at the new bank and flight-path angle. The reported pose is derived from the resulting state.

| Parameter | Default and rationale |
|---|---|
| Step and cruise | 8 ms; 15 m/s nominal command, 10–25 m/s command range. |
| Speed response | 2 s first-order time constant; ±1 m/s² acceleration. |
| Bank response | Second-order, 2 rad/s natural frequency and 0.9 damping ratio from A0. Maximum wind-axis bank 35°, rate 45°/s, and angular braking/acceleration 180°/s² for a finite stopping-distance guard. |
| Flight-path and pitch | Flight-path angle capped at ±10°, with 1 s time constant and 10°/s default slew. Actual nose-up Euler pitch rate capped at 20°/s. |
| Angle of attack | Trim target $-1^\circ+4^\circ\, n(15/V)^2$, saturated at ±12° with 0.8 s response. Gives 3° at level 15 m/s and higher trim angle at lower speed or greater load. |
| Stall proxy | Synthetic one-g reference speed 8 m/s with 1.20 multiplier. Protected one-g speed is 9.6 m/s, so level trim is feasible throughout the cruise range. Minimum effective load is 0.25 g. |

### Envelope behavior

Command saturation and active protections appear in snapshot diagnostics. The model reduces the bank target according to available speed and retains bank travel for arresting the current roll. A deceleration guard reserves speed for level flight at the larger of current bank and its projected stopping angle. Positive flight-path rate is limited by residual load authority. Pitch-rate allocation limits flight-path and trim rates while preserving the wind-axis/body rotation composition. Non-finite inputs and unreachable candidate states raise diagnostics. The pure step does not mutate the input or advance time on rejection.

For a +35° bank and +10° climb demand at 10 m/s, bank and climb limits engaged. At 10 s the result was 10.0000 m/s, 23.5846° bank and 6.1072° flight-path angle. The minimum ratio $V/(V_{S1}\sqrt n)$ was 1.200000. Starting from 18 m/s and +35° bank with the same demand and a 10 m/s target exercised protected deceleration. At 18 s the result was 10.0816 m/s, 24.8244° bank and 10.0000° flight-path angle. Minimum ratio was 1.209793. A deliberately infeasible state at 34° bank with an outward rate of 44°/s raised `EnvelopeError` identifying insufficient bank travel to stop the roll. The request left position and time at their original values.

## Public interface

| Surface | Contract |
|---|---|
| `Config`, `Command`, `State`, `Snapshot` | Frozen data classes. SI units with radians, ENU vectors, and row-major body-to-ENU rotation. A caller can provide a feasible non-trim `State`. |
| `trim_state(config, position=…, airspeed=…, air_course=…, flight_path_angle=…, bank=…)` | Build a feasible airborne state at time zero. Provide matching command values to hold trim. |
| `step(config, state, command, interval_s=None)` | Advance one fixed midpoint step with the command held. Returns a snapshot with the new `state`; a shorter final interval is supported for exact-time validation. |
| `observe(config, state, command)` | Evaluate the same pose and instantaneous command-dependent diagnostics without advancing. Rates and load can change immediately at a command boundary while pose and integrated state stay continuous. |
| `EnvelopeError` | Specialized `ValueError` for an infeasible state or candidate step. Step diagnostics include the stage and start time. |

The snapshot exposes the ground velocity/course, body-to-ENU orientation, body heading/roll/pitch, speed and course rates, flight-path and body pitch rates, effective load, stall ratio and margin status. Its integrated state carries position, speed, air course, flight-path angle, wind-axis bank/rate, $\alpha$, and time. The wind-axis bank rate and body Euler pitch rate are distinct from body angular velocity.

## Deterministic validation

Run from the repository root.

```bash
PYTHONPATH=src/webot_package PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover \
  -v -s src/webot_package/test -p test_fixed_wing_model.py
```

| Test case | Measured result |
|---|---|
| Level straight flight at 10, 15, 20 and 25 m/s on all four cardinal headings | Max 10 s displacement residual **6.31 × 10⁻¹² m** across the 16 cases. Altitude stayed constant. At 15 m/s the nominal displacement was 150 m. |
| ±25° level turn at 15 m/s | Analytical radius **49.202740703 m**, numerical quarter-turn radius **49.202752897 m** for each direction. Analytical and measured periods both **20.609995831 s** to nine decimal places. Max circle closure **6.96 × 10⁻⁹ m**, max radial error **2.44 × 10⁻⁵ m**, and max heading error **4.65 × 10⁻¹³ rad**. |
| Steady ±8° climb/descent, straight and +25° bank | Vertical residual **4.67 × 10⁻¹² m** straight and **4.81 × 10⁻¹² m** banked. Inclined radius residual **1.21 × 10⁻⁵ m**. Effective loads **0.990268 g** straight and **1.092640 g** banked. Composed rotation agreed with independent matrix multiplication, with orthonormal rows and determinant +1. |
| Unsaturated response at 2 s | Absolute speed, bank and flight-path errors versus closed form **9.84 × 10⁻⁷ m/s**, **1.12 × 10⁻⁶ rad** and **1.52 × 10⁻⁷ rad**, respectively. |
| Speed changes, roll-in/out, reversals and combined climb commands | Across transition tests, max measured longitudinal acceleration **1.000000 m/s²**, max wind-axis bank rate **44.999998°/s**, and max actual body pitch rate **20.000000°/s**. The pitch-cap stress case used faster climb/trim response settings to exercise the limit. Minimum effective load across these runs **0.637395 g**; minimum stall ratio across envelope tests **1.200000**. |
| Reproducibility | Two identical command replays returned **400 exactly equal snapshots**. |

### Timestep refinement

The smooth unsaturated case commanded 16 m/s, 8° bank and 3° climb for 3.2 s. The metric is final ENU position distance from a 0.25 ms reference.

| Step | Position error | Previous error / current |
|---|---:|---:|
| 8 ms | 2.35475 × 10⁻⁶ m | — |
| 4 ms | 5.88767 × 10⁻⁷ m | 3.9995 |
| 2 ms | 1.45681 × 10⁻⁷ m | 4.0415 |

## Contract decisions and limitations

The implementation follows A0's flight and frame contract. It uses composed pitch during integration to enforce the 20°/s cap at finite step size. It rejects configurations where bank motion alone could consume all pitch-rate authority instead of adding a separate bank-rate intervention for those configurations. The conservative deceleration rule can hold speed above the requested setpoint while banked. Near active constraints, reachable-interval limiting and diagnostic rejection handle discrete stages; the second-order convergence result covers smooth unsaturated motion. The envelope is synthetic and intentionally limited to shallow coordinated flight. There is no stall dynamics, power budget, terrain clearance model or real-aircraft calibration.

**GO for FW-A2.** A2 will design explicit platform selection alongside the independent Webots adapter. The ADR now requires separate aircraft, environment and payload configuration where feasible and focused multirotor regression checks when shared launch or simulation code changes. This slice ran isolated model tests. It did not run Webots or exercise multirotor launch behavior.

## Files delivered

- Created `src/webot_package/webot_package/fixed_wing_model.py`.
- Created `src/webot_package/test/test_fixed_wing_model.py`.
- Created `docs/vslam-fw-a1-report.md`.
- Updated `docs/adr/fixed-wing-webots-platform.md` with platform modularity requirements.
