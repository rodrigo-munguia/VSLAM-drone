# Proposed fixed-wing disturbance model V1

The fixed-wing V1 input for constant horizontal mean wind is implemented in FW-A3b. The remaining disturbance and response equations describe future experiments. See the [decision record](../adr/fixed-wing-wind-and-turbulence.md) and [literature inventory](../evidence/vslam-fw-a3a/REFERENCES.md).

## Frames and state

World and wind vectors are ENU, in metres and m/s. Wind points **toward** its destination. Convert meteorological from-directions at input. Angles are radians, positive course counterclockwise from east. Body is FLU. Let `p, V, ψ, γ, φ, φ̇, α, t` be position, true airspeed, air course, air flight-path angle, wind-axis bank, bank rate, angle of attack and simulation time. FW-A1 uses negative wind-axis bank for a left turn.

```text
U = V cos γ
v_a = (U cos ψ, U sin ψ, V sin γ)
v_g = v_a + w(p,t)
ṗ = v_g
ground course = atan2(v_g,N, v_g,E), if horizontal norm is usable
R_body_to_ENU = Rz(ψ) Ry(-γ) Rx(φ) Ry(-α)
body heading = atan2(R[1,0], R[0,0]) when the projection is usable
```

Air course, ground course and body heading have different meanings. Bank and alpha can separate body heading from air course even in calm air. Ground velocity remains derived for A3b. Airspeed and aerodynamic/load calculations use the air-relative state. Ground projection, mission gates, position bounds and pose read-back use geographical state.

## Wind triangle and bank demand

For ground direction `T=(cos χ,sin χ)`, use left normal `N=(-sin χ,cos χ)`, and `w_t=w_h·T, w_n=w_h·N`. On the positive air-tangent branch:

```text
c = sqrt((U-|w_n|)(U+|w_n|))
G = w_t + c
ψ = χ + atan2(-w_n,c)
v_a,h = c T - w_n N
```

Require `|w_n|<U`, and both `c` and `G` above declared numerical floors. Equality is a singular tracking boundary. Reject negative progress, including headwind with `w_t≤-c`. The alternative negative air-tangent root and tailwind-enabled backwards flight are outside this contract. Handle reversal as a newly directed tangent with a feasible connecting path, never an instantaneous heading change. Strong tailwind may be triangle-feasible while exceeding turning, bank slew, acquisition or terrain limits.

For uniform wind, constant `U` and a prescribed directed ground curvature `κ=dχ/ds_g`, the change of air course per change of ground course is `dψ/dχ=1+w_t/c=G/c`. Thus:

```text
χ̇ = κ G
ψ̇ = κ G²/c
A_n = g cos γ + V γ̇
φ_required = -atan(U ψ̇ / A_n)
load = A_n / (g cos φ)
stall_ratio = V / (V_stall sqrt(load))
```

The FW-A1 turn relation uses `U`, not `G`, in the air-relative denominator. In steady level flight `φ=-atan(V κ G²/(g c))`. On a full circle with `|w_h|<U`, the largest course-rate and bank magnitudes are on the tailwind tangent. Pure crosswind yields `G=c` and `ψ̇=κ c`. For varying `U` or wind, use `ψ̇=χ̇+(-U ẇ_n+w_n U̇)/(U c)`, with `ẇ_n=N·(∂_t w_h+∇w_h ṗ)-χ̇ w_t`. This derivative is a relationship for smooth inputs, not a guidance law for rough turbulence.

A ground grade `dz/ds_g` requires `V sin γ+w_U=G(γ) dz/ds_g` in steady conditions. Solve the bounded shallow-flight root when supporting wind on grades. A3b should start with horizontal constant wind and level routes. Nonzero upward wind or grade under wind stays rejected until the bounded vertical inverse, authority and altitude tracking are validated. The calm inclined path remains unchanged.

## Implemented A3b input

Both fixed-wing mission launchers accept a named source resource or explicit JSON path through `--disturbance`. Accepted keys are exactly `version: 1`, a lower-case hyphenated `id`, and `mean_wind_enu_mps` with three finite numeric ENU components. The up component must be zero. Omission and explicit W0 preserve the calm native log. An explicit profile is recorded in the manifest even at zero. The accepted nonzero subset is fixed-wing, level geometry, below commanded airspeed, with the existing reserve verified across the directed arc and straight tangents. The geographical event cursor and air-relative model limits remain in force. [Implementation and runtime evidence](../evidence/vslam-fw-a3b/REPORT.md)

## Environmental field proposal

`w(p,t)=w_mean+Σ a_j h_j(t)+q(t)`. A3b uses constant horizontal `w_mean`. A3c adds finite-time ENU gusts and a temporal, trajectory-sampled process. A gust has an explicit time, direction vector and amplitude. A raised-cosine rise uses `0.5(1−cos(πs))` for normalized time `s` from 0 to 1. Follow with an optional plateau and mirrored fall. Return zero at and outside both endpoints. Join values and first derivatives continuously. A time pulse does not define spatial coherence.

For each ENU noise component, define a stationary first-order Gaussian process on a separate uniform lattice of period `Δ_e`:

```text
a_i = exp(-Δ_e / τ_i)
q_i[0] = σ_i z_i[initial]
q_i[k+1] = a_i q_i[k] + σ_i sqrt(1-a_i²) z_i[k]
z are independent standard normal samples per axis and index
```

The nodal covariance is `σ_i² exp(-|lag| Δ_e/τ_i)`. Use numerically stable `-expm1(-2Δ_e/τ_i)` under the square root. Sample between knots by linear interpolation. Interpolation modifies off-grid covariance and cannot be treated as an exact continuous-time OU realization. The design is deliberately temporal and uniform in space for one aircraft. No spatial replay or cross-aircraft correlation is implied. Gaussian draws are unbounded. Out-of-envelope conditions fail explicitly; do not clip the generator to force a passing run.

## Execution, replay and diagnostics

The configuration separates geography, environment disturbance, aircraft response, guidance tuning and mission profile. The disturbance layer owns simulation-time-indexed immutable samples. Record a versioned random/normal algorithm, seed, component tags, indexing, epoch, `Δ_e`, initialization mode, parameters, config digest and optional sampled sequence digest. Distinct component keys prevent call order or diagnostics from changing draws. Incremental implementations retain filter checkpoints and provisional state until commit. A failed step, render or input retry does not advance the process. The reproducibility claim is exact for identical versioned configuration and numeric environment, with sample bytes available for stricter replay across implementations.

Sample the field at the start and candidate midpoint for the explicit midpoint position update. Evaluate the endpoint for diagnostics and validity. Keep the calm branch on the original arithmetic path. A shorter final integration step queries the same environmental timeline. Refining the aircraft step while reusing that timeline enables convergence against one forcing realization. Changing the environmental lattice, distribution algorithm or seed even with identical other parameters defines a different realization. Discontinuities are rejected or treated as explicit events in future numerical tests.

A3b guidance has an explicit perfect constant-wind input. Disturbance truth and guidance information remain separate. Compute a ground-course correction from the existing geographical feedback. Convert the desired ground tangent and curvature to feasible air-course and bank targets while applying the existing command clamps and slew. Initialize on the authored location with a feasible crabbing air trim and verify the composed body pose at tick zero. Detect near-zero ground speed before any preview division. Steady screening checks worst locally feasible bank, bank/stall reserve, positive ground progress and valid grade. Runtime validates actual airspeed/load, bank, pitch, progress, corridor, clearance and finite state at established commit boundaries. Transient shortfalls should be distinguishable from persistent loss of progress. Report a stable reason and last valid state. Never silently change speed, skip a gate or commit an invalid pose.

Potential future diagnostics include truth wind, guidance wind fed to the law, nominal/actual air vectors, committed ground velocity, courses and body heading, realized bank/load, slope and progress margins, active limit, environment index and rejection stage. These are proposed sidecar/native additions for a later slice, with calm telemetry compatibility preserved.

## Disturbance response boundary

Direct advection is the FW-A3c ablation baseline. Its ground-velocity derivative can contain unrealistically direct gust acceleration. The default FW-A3c response uses a supplemental **ground-velocity** state `u` driven by the fluctuations, with `u̇_i=(δw_i-u_i)/τ_response,i`. The velocity relationship is `v_g=v_nom,air+w_mean+u` and `v_actual,air=v_g-(w_mean+δw)`. This gives inertial continuity for a wind step. Do not add `δw` a second time. Compute realized true airspeed, course and flight path from the resulting air vector and check the realized envelope. Attitude should use a validated air-relative frame with bounded bank/alpha response and continuous pose. The default rotational couplings and bandwidths are uncalibrated engineering assumptions. No independent Euler jitter, artificial motor noise or specific-force claim is implied.

## Implemented A3c extension

V1 named and custom files retain their original meanings. V2 adds a required unsigned 64-bit seed, a gust list, and a turbulence object with explicit enable switch, model name, axis standard deviations and correlation times. The mean remains horizontal. Fluctuating up velocity is supported. The native launchers accept a seed override and independent response selection. See the [execution guide](../guides/unified-mission-execution.md#fixed-wing-gusts-and-turbulence) and [A3c report](../evidence/vslam-fw-a3c/REPORT.md) for schemas, profiles and experiments.

The A3c forcing uses an immutable 0.05 s grid, epoch zero, per-axis SHA-256 derived seeds, Python Random Gaussian draws, stationary Gaussian initialization and exact nodal transition coefficients. There is no ambient field evolution from querying the timeline. Fixed-wing stages evaluate that same timeline with linear interpolation. A retry has no random or filter state side effect. Precomputing the bounded mission horizon makes ordering and partial-step reads deterministic. A3c supports normal aircraft steps. The legacy calm/constant path retains its short-interval API.

For response-enabled runs, bounded components of effective advection track fluctuating ENU forcing. A positive leftward fluctuation biases the existing bank command, and an upward component biases the native flight-path command. Both biases use bounded first-order updates and the existing FW-A1 response, command caps, attitude composition and state guards. The response time step uses the exact fixed-target first-order change with a per-step slew cap. At start, midpoint and end, each candidate uses the correct forcing, effective flow and response state. Its committed position increment is the exact midpoint quadrature for that step. Ill-conditioned or out-of-envelope candidates raise before committing the pose and response state. No model gains are changed.

With nominal model air velocity `v_nom`, mean `m`, raw fluctuation `f` and filtered perturbation `u`, response-enabled propagation uses `v_ground = v_nom + m + u`, and reports `v_actual_air = v_ground − (m+f)`. The disabled ablation substitutes `u=f` and zero attitude biases. Existing FW-A1 gauges still protect nominal states. Additional checks enforce ambient-relative airspeed, flight-path and apparent alpha, and use actual airspeed to check stall against the modeled load. That load is a kinematic approximation. The body pose follows the existing response-state orientation with no independent rotational jitter. The reconstructed apparent air course and sideslip are diagnostics, not a separately applied pose rotation or an identified aerodynamic model.
