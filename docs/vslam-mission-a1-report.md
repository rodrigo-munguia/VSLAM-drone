# VSLAM-MISSION-A1 — Common aerial mission contract and capability validation

**Status:** PASS · **GO for MISSION-A2**  
**Baseline:** [MISSION-A0 audit](vslam-mission-a0-audit.md) · [Mission ADR](adr/unified-aerial-mission-architecture.md)  
**Contract:** [Aerial mission and execution profile V1](contracts/aerial-mission-v1.md)

## Executive summary

The standalone V1 module validates strict JSON mission and execution-profile files and returns frozen normalized records. Semantic validation requires an explicit executor capability record. The same rectangle validates under fixed-heading and tangent-heading multirotor profiles and an aircraft-managed fixed-wing profile. A fixed-wing executor rejects the hover action in the orbit-and-hover fixture with its source item ID and path.

## Implemented surface

`load_mission(path)` validates named local ENU registration, explicit world-up or home-relative-up altitude, ordered items and globally unique item IDs. It recognizes stop/fly-through waypoints, standalone lines and arcs, finite orbits, explicit circuits, rounded waypoint sequences and hover. `load_profile(path)` validates platform and guidance selection, heading, speed kind and limits, navigation source, entry, terminal and cancellation selections. The loaders raise `ContractError` containing a structured `Diagnostic` on a structural failure.

`validate_semantics(mission, profile, capabilities)` returns an ordered diagnostic tuple and leaves both documents unchanged. The checks distinguish platform restrictions, allowed sets for the intended executor, recognized but deferred functionality and profile consistency. The validator requires `ground_horizontal` speed for multirotor and `air_total` for fixed wing, compares target with declared maximum, and rejects fixed-wing stop, hover and stationary lifecycle policies even if an executor advertises them. It reports deferred actions for spline, survey patterns, generic repetition/branching, speed overrides, advanced altitude, rotation, vertical and fixed-wing takeoff/landing, and VTOL. Explicit and look-at heading are deferred.

### Representative diagnostics

| Input | Code | Field path | Item | Required capability |
|---|---|---|---|---|
| Duplicate arc radius key | `duplicate_key` | `$.items[0].radius_m` | `turn` | — |
| Hover under fixed wing | `unsupported_capability` | `$.items[2]` | `inspect` | `items:hover` |
| Arc missing from chosen executor | `unsupported_capability` | `$.items[0].segments[1]` | `east-turn` | `items:arc` |
| Fixed-wing brake-to-hold cancellation | `unsupported_capability` | `$.cancel` | — | `cancel:brake_to_hold` |
| Target above maximum | `speed_exceeds_maximum` | `$.speed.target_mps` | — | — |
| Reserved VTOL transition | `deferred_item` | `$.items[1].type` | `transition-out` | `items:vtol_transition` |

## Validation and limits

**19 focused standard-library tests passed.** They cover all supplied mission/profile fixtures, shared-mission equality, frozen values, structural ranges and types, duplicate keys and IDs, stable diagnostics, explicit executor subsets and deferred vocabulary. The isolation test uses Python `-I -S` with the package source explicitly inserted. It checks that ROS, Webots, NumPy and PyYAML are absent from the loaded modules and that a mission load reads only the requested path.

```bash
PYTHONPATH=src/webot_package PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover \
  -v -s src/webot_package/test -p test_mission_contract.py
```

V1 follows the MISSION-A0 example field names. It makes these authoring details explicit: an arc uses a nonzero sweep smaller than one revolution, an orbit represents a full turn, an open rounded sequence has one pass, and circuit IDs share the mission-wide uniqueness scope. The `hold` and `brake_to_hold` tokens represent multirotor terminal and cancellation policies, respectively. The initial fixed-wing lifecycle uses `end_simulation`; validation of a continued-flight terminal path belongs to a later geometry/execution slice. Deferred stubs have bounded fields rather than accepting arbitrary content.

The tests deliberately accept a structurally valid circuit with disconnected segments. A1 gives no certification of tangent joins, collision clearance, dynamic feasibility, frame resolution or runtime support. All 12 existing FW-A1 model tests also passed from source. No Webots launch or ROS build ran. The legacy mission, launch, controller, fixed-wing, SLAM and Zaca files were preserved.

**GO for MISSION-A2.** The authoring and capability contracts are ready for a separate geometric compiler and its continuity and projection tests.

## Files created

- `src/webot_package/webot_package/mission_contract.py`
- `src/webot_package/test/test_mission_contract.py`
- `docs/contracts/aerial-mission-v1.md`
- `docs/contracts/examples/earth-rectangle.mission.json`
- `docs/contracts/examples/earth-racetrack.mission.json`
- `docs/contracts/examples/stopped-out-and-back.mission.json`
- `docs/contracts/examples/orbit-and-inspect.mission.json`
- `docs/contracts/examples/deferred-vtol-example.mission.json`
- `docs/contracts/examples/mc-fixed.profile.json`
- `docs/contracts/examples/mc-forward.profile.json`
- `docs/contracts/examples/fw-forward.profile.json`
- `docs/contracts/examples/mc-stopped.profile.json`
- `docs/contracts/examples/mc-orbit.profile.json`
- `docs/vslam-mission-a1-report.md`
