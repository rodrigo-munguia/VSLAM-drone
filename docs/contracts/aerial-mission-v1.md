# Aerial mission and execution profile V1

**Scope** Authoring, normalization and capability validation  
**Architecture** [Unified aerial mission ADR](../adr/unified-aerial-mission-architecture.md)  
**Implementation** [mission_contract.py](../../src/webot_package/webot_package/mission_contract.py)

A mission specifies registered geography and ordered actions. A separate profile selects execution policies. The caller supplies a third input, the intended executor's capabilities. An empty diagnostic tuple establishes compatibility with that declared executor contract. Geometry, dynamic feasibility, clearance and runtime integration are later validation gates.

## Document structure and units

Both inputs are strict UTF-8 JSON objects. Version fields are integer `1`. Each object uses an explicit field list. Duplicate keys, extra fields and missing required fields are rejected. IDs and registration names are nonempty strings without edge whitespace. Numerical fields accept finite JSON integers and decimals where a real number is specified, with no string or boolean coercion. Laps use positive JSON integers. Linear measurements and positions use meters, speed uses meters per second, and duration uses seconds. Serialized angles use fields ending in `_deg`.

A mission requires `schema_version`, `id`, `frame` and a nonempty ordered `items` array. The `frame` object requires `registration` and `altitude`. `registration` names a caller-resolved local ENU frame. Coordinates follow east, north, up, with positive Z above the declared datum. `world_up` uses the registered world's vertical datum. `home_relative_up` adds a separately resolved home Z, while XY still uses the named registration. AGL, geodetic coordinates, home resolution and terrain queries are outside V1.

Every item requires `id` and `type`. Item IDs are unique across the mission, including circuit segments. The remaining fields are specific to the type.

| Type | Required additional fields | Meaning |
|---|---|---|
| `waypoint` | `enu: [e,n,z]`, `arrival` | `stop` requires settling before progression. `fly_through` requests moving passage, subject to geometry and executor acceptance. |
| `line` | `from: [e,n,z]`, `to: [e,n,z]` | Straight horizontal segment with authored endpoint heights. |
| `arc` | `center_xy: [e,n]`, `radius_m > 0`, `start_deg`, `sweep_deg`, `z_m: [start,end]` | Angle measured CCW from east around the center. Positive sweep turns left, negative turns right. Require `0 < abs(sweep_deg) < 360`. A full turn is an orbit. |
| `orbit` | `center_xy: [e,n]`, `radius_m > 0`, `start_deg`, `direction: cw or ccw`, `laps`, scalar `z_m` | Finite horizontal circle at fixed altitude, starting at the given radial angle. |
| `circuit` | `laps`, `segments` | Ordered group of at least two line or arc objects with their own IDs. Identifies a requested closed path for subsequent geometric checks. |
| `rounded_waypoints` | `closed` (boolean), `laps`, `radius_m > 0`, `vertices: [[e,n,z], …]` | Request tangent fillets at interior corners or at all corners on a closed path. At least two vertices on an open sequence and three on a closed one. Open sequences require one lap. |
| `hover` | `at: [e,n,z]`, `seconds > 0` | A stationary, timed multirotor action, with time intended to begin after settling. It is distinct from a moving orbit. |
| `vertical_takeoff` | `from: [e,n,z]`, `to: [e,n,z]` | Initial native multirotor velocity action from an audited ground-contact datum to cruise altitude. |
| `vertical_land` | `from: [e,n,z]`, `to: [e,n,z]` | Final native multirotor velocity action from a settled approach to verified grounded completion. |

The directed tangent, arc length, altitude interpolation, centerline continuity, exact waypoint acceptance, and entry/exit geometry are compiler or execution concerns. The loader stores the authored numbers.

A full-flight plan pairs one initial takeoff with one final landing and includes at least one airborne moving block. Vertical actions keep their XY fixed, ascend or descend in the stated direction, and join the adjoining airborne endpoints exactly within compiler tolerance. They are typed actions outside the horizontal path length. The native velocity executor supports the audited `earth_aerial.wbt` pad at `(0, 0)` with the aircraft reference point at **15.57 m world-up** on landing gear. Terrain beneath it is 15.50 m. The separately registered Zaca entrance uses zaca-entrance/world_up, pad XY (0,0), collision surface −17.809 m and touchdown reference −17.739 m. The spawn pose and first GPS height are distinct from the ground datum. Airborne blocks retain the constant-altitude rule. Both the timed unified-reference executor and fixed wing reject these actions. Existing plans without them retain implicit startup and airborne terminal behavior.

### Deferred items

Reserved V1 placeholders load structurally and return `deferred_item` during semantic validation. `vtol_transition` requires `from` and `to` ENU triples and a nonempty `to_mode`. The remaining reserved types use `id` and `type` only. Those names are `spline`, `survey`, `lawnmower`, `corridor_scan`, `figure_eight`, `racetrack`, `spiral`, `helix`, `repeat`, `branch`, `speed_change`, `altitude_profile`, `rotate_in_place`, `fixed_wing_takeoff` and `fixed_wing_land`. The racetrack example uses the supported explicit `circuit` representation. Richer fields for the reserved types require a later contract.

## Execution profile

All listed top-level fields are required. The profile contains neither aircraft dynamics nor payload, wind, environment or SLAM configuration.

| Field | Values |
|---|---|
| `profile_version`, `id` | Version `1` and a profile identifier. |
| `platform` | `multirotor` or `fixed_wing`. |
| `guidance` | `stop_and_go` or `continuous_holonomic` for multirotor. `continuous_fixed_wing` for fixed wing. These strings identify intended guidance modes. |
| `heading` | Object with `type`. `fixed` additionally requires finite `heading_deg`, CCW from east. `path_tangent` and `aircraft_managed` take no additional fields. Fixed wing requires `aircraft_managed`. `explicit` and `look_at` are reserved type-only placeholders and return `deferred_heading`. |
| `speed` | Object with `kind`, positive `target_mps`, and optional positive `max_mps`. Multirotor uses `ground_horizontal`, and fixed wing uses `air_total`. Equal target and maximum are allowed. Target above maximum is a semantic error. The maximum is an explicit limit, distinct from the desired target. |
| `navigation_source` | `simulator`, `slam_odometry` or `slam_legacy`. An executor must explicitly advertise its source. The comparison fixtures use `simulator`. |
| `entry` | `first_tangent` requests moving entry at the first available tangent. `acquire_first_waypoint` requests multirotor acquisition of a first point. V1 fixed-wing profiles use `first_tangent`. |
| `terminal` | `end_simulation` requests explicit simulator termination. `hold` requests multirotor stationary hold. |
| `cancel` | `end_simulation` requests explicit simulator termination on cancellation. `brake_to_hold` requests multirotor braking and stationary hold. |

For fixed wing both terminal and cancel require `end_simulation` in the V1 vocabulary. Future continued flight needs an explicitly validated continuation representation. In simulation, any terminal policy must be applied at a valid state by a later runtime executor. A multirotor forward-oriented profile uses `continuous_holonomic` with `path_tangent`. Ground course and aircraft heading are distinct, especially for future fixed-wing wind operation.

## API and validation behavior

- `load_mission(path) -> Mission` and `load_profile(path) -> ExecutionProfile` read only the supplied path. Parse and structural failures raise `ContractError` with one `.diagnostic`. Filesystem errors use the underlying `OSError`.
- Loaded records are frozen, with tuples for sequences and parameter pairs. `item.parameter(name)` returns a normalized parameter. JSON object member order is immaterial; item, segment and vertex ordering is preserved. Real-valued fields normalize to finite Python floats, lap and version fields to integers. Loaded mission equality is independent of the profile and suitable for comparing metadata inputs. Python object hashes are not a persistent serialization or experiment digest.
- `Capabilities` declares a platform and allowed names per executor in `guidance`, `items`, `heading`, `speed`, `navigation_source`, `entry`, `terminal` and `cancel`. Each collection is stored as a frozenset. Item names match `type`, except waypoints require `waypoint.stop` or `waypoint.fly_through`. Circuit support includes an explicit `circuit` claim and checks on each child type. Supply the capability record for the actual intended mode. Test fixtures are declarations of intended behavior, not evidence that a corresponding executor runs.
- `validate_semantics(mission, profile, capabilities) -> tuple[Diagnostic, ...]` uses the two loaded documents and the declared executor. Platform rules prevent a fixed-wing record from authorizing hover, stop waypoints or stationary lifecycle policies. A platform mismatch is reported before other checks; incompatible or deferred syntax remains diagnosable, while executor membership checks use only a matching platform record.
- Diagnostics have `code`, `path`, `message`, optional `item_id`, and optional `required_capability`. Paths identify the referenced JSON document field from its root (`$`). Semantic diagnostics visit profile fields in a fixed order, then mission items in document order and circuit children in segment order. Capability requirements use `category:value`. Stable machine codes include `unsupported_version`, `invalid_json`, `duplicate_key`, `unknown_field`, `missing_field`, `unknown_item_type`, `invalid_segment_type`, `duplicate_id`, `invalid_type`, `invalid_value`, `invalid_dimension`, `invalid_range`, `nonfinite_number`, `platform_mismatch`, `unsupported_capability`, `speed_exceeds_maximum`, `deferred_item` and `deferred_heading`.

## Fixtures

| Geography | Profiles or expected outcome |
|---|---|
| [Rounded rectangle](examples/earth-rectangle.mission.json) | [MC fixed](examples/mc-fixed.profile.json), [MC tangent](examples/mc-forward.profile.json), [FW aircraft-managed](examples/fw-forward.profile.json). All use the same 65 m fillet request and two laps at 60 m world altitude. |
| [Explicit racetrack](examples/earth-racetrack.mission.json) | Lines and arcs under the FW profile. |
| [Stopped sequence](examples/stopped-out-and-back.mission.json) | [MC stopped](examples/mc-stopped.profile.json) with home-relative altitude and stop arrival. |
| [Orbit and hover](examples/orbit-and-inspect.mission.json) | [MC orbit](examples/mc-orbit.profile.json) accepts the hover with an appropriate capability declaration. The FW profile reports `items:hover` at `$.items[2]`, item `inspect`. |
| [Deferred VTOL](examples/deferred-vtol-example.mission.json) | Structurally recognized vertical and transition actions produce `deferred_item` diagnostics. |
