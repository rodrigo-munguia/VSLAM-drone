# VSLAM-MISSION-A2 — Common geometric path compiler

**Status:** PASS · **GO for MISSION-A3**  
**Baseline:** [MISSION-A0 audit](vslam-mission-a0-audit.md) · [MISSION-A1 report](vslam-mission-a1-report.md) · [Mission ADR](adr/unified-aerial-mission-architecture.md)  
**Authoring format:** [V1 mission and profile contract](contracts/aerial-mission-v1.md)

## Executive summary

The standard-library compiler turns a normalized V1 mission into immutable spatial reference geometry and action boundaries. The canonical rectangle compiles identically under the two multirotor profiles and the fixed-wing profile. The rectangle measures **768.407044966673 m per lap**, and the explicit racetrack measures **736.991118430775 m per lap**. Both match their analytical lengths to within 2.3 × 10⁻¹³ m. Bounded projection selects the intended branch at a crossing even when another branch is closer.

## Public interfaces and coordinates

| Surface | Contract |
|---|---|
| `compile_mission(mission) -> CompiledMission` | Takes a structurally loaded MISSION-A1 record. The caller separately validates the selected executor's capabilities. Returns original ID and frame, ordered `entries` of `Path` or `Boundary`, and a `paths` accessor for moving blocks. The compiler accepts no platform or execution profile. |
| `Line`, `Arc` | Frozen primitives with horizontal length, bounded local `evaluate(s)`, and analytical `project(xy, bounds=...)` returning local progress. Arc angles are radians internally. |
| `Path`, `PathSection`, `Segment` | A continuous moving block, its ordered sections, and the primitive records held in those sections. Section offsets index single traversal segments. Path offsets index the sections including finite repeats. Segment IDs are rooted in canonical source paths, with deterministic suffixes for generated fillets/lines. Segments also retain the source item ID and source path. A generated waypoint leg records the origin waypoint ID as well as the destination. |
| `Path.evaluate(s, wrap=False) -> PathSample` | Returns ENU, horizontal unit tangent, signed curvature, altitude and grade, segment ID and source item ID, local segment progress, unwrapped and wrapped block progress, finite traversal length, section index and zero-based section lap index. |
| `Path.lookahead(s, distance, wrap=False)` | Adds nonnegative horizontal distance across joins and interior lap seams. Finite lookahead clamps to the final endpoint. |
| `Path.project(xy, segment_ids=None, bounds=None, wrap=False) -> Projection` | Returns the reference sample, signed cross-track error and planar distance. Filter by allowed IDs, an inclusive unwrapped progress interval, or both. |
| `GeometryError.diagnostic` | Provides a stable code, authored path, item ID and message. Invalid evaluation and projection queries raise `ValueError`. |

All moving geometry uses horizontal arc length, with meters and a local ENU frame. East and north describe XY, and positive Z is up relative to the authored datum. The compiled frame is carried through unchanged, including `home_relative_up`. No home offset, terrain elevation or site registration is resolved here. Curvature is positive for a left turn viewed from above. A line has constant tangent and zero curvature. An arc has a directed tangent and signed reciprocal-radius curvature. Altitude changes linearly along each line or arc's horizontal length. Joins enforce position, tangent and altitude continuity, while curvature and altitude gradient may change at joins.

## Compilation and progress

The compiler builds a fillet using the requested radius and trims each adjacent leg by radius times the tangent of half the absolute heading change. It checks the sum of adjacent trims against each leg, separates near reversal from collinearity, retains collinear vertices on straight legs and rejects insufficient trim space. Exactly meeting trims require no zero-length straight segment. A closed rounded sequence starts at the first vertex's outgoing tangent point. This yields `(-55, -100, 60)` with an eastbound tangent for the canonical rectangle. Rounded sequences currently require constant vertex altitude. Use explicit lines and arcs to author varying altitude until corner altitude semantics are defined.

An explicit circuit validates every join and its closing seam. Orbits store one full-turn primitive and evaluate both directions with the authored entry phase. Each repeated section stores one copy of its geometry, a one-lap length, and a finite lap count. An orbit can share a moving block with its tangent exit line without expanding repeated laps. A block made entirely of one closed section exposes `one_lap_length` and `lap_count` directly. An open block with repeated sections retains those counts on its sections.

By default, block progress is finite and unwrapped from zero to `Path.length`. Evaluation uses the following segment at an interior boundary and the final segment at the finite endpoint. An interior lap seam starts the next lap. Closed blocks accept `wrap=True` for periodic evaluation with signed unwrapped progress beyond either end. The wrapped progress is the one-lap phase for a closed block and equals block progress for an open block. A closed finite endpoint has wrapped phase zero while preserving the last segment's one-sided curvature and grade. Repetitions are spatial metadata, with no dependence on time or cruise speed.

A stopped waypoint or hover is an explicit boundary between moving blocks. Stops permit a reversal at the same position. A fly-through waypoint is a marker on a continuous moving block, or a standalone boundary when there is no moving geometry. Consecutive authored waypoints define straight legs. Explicit primitives must already meet at any connecting waypoint or action. The compiler inserts no additional entry, exit, braking or hold geometry. Hover duration is preserved for a future executor.

## Projection and numerical behavior

Line projection clamps the analytical dot-product progress to the search interval. Arc projection considers the radial candidate and bounded endpoints. At an arc center within tolerance it uses the lowest allowed local progress. Composite projection accepts an active segment ID, a set of neighboring IDs or an unwrapped interval to prevent a jump at a crossing. Wrapped intervals can straddle a closed seam, including across zero. Periodic visits use the first intersecting portion and at most a small constant number of adjacent occurrences per primitive. A full occurrence contains any later partial search footprint. Equal distances within tolerance favor earliest unwrapped progress, then traversal order at a shared boundary. At an exact boundary, projected provenance can therefore belong to the preceding segment while ordinary evaluation selects the next one.

Signed cross-track error is the horizontal tangent cross the vector from reference to query. Left is positive. Distance is Euclidean in XY. For example, the query `(13, 4)` at a bounded eastbound line ending at `(10, 0)` has **+4 m** cross-track and **5 m** distance.

The positional tolerance has a 10⁻⁸ m floor and uses eight ULPs at the compared scale when that is larger. The unit-tangent tolerance is 10⁻⁸ and near reversals within 10⁻⁶ rad of π are rejected. Nonfinite or numerically unresolved primitives and traversal lengths are rejected.

## Measured geometry

| Fixture or check | Result |
|---|---|
| Shared rounded rectangle | Four straights of 110, 70, 110 and 70 m plus four 65 m-radius quarter arcs. Length **768.407044966673 m** per lap and **1536.814089933347 m** for two laps. Analytical length residual **2.27 × 10⁻¹³ m**. Maximum position/tangent join residuals, including the seam, **1.59 × 10⁻¹⁴ m / 2.45 × 10⁻¹⁶**. |
| Explicit racetrack | Two 180 m straights and two 60 m-radius semicircles. Length **736.991118430775 m** per lap and **1473.982236861551 m** for two laps. Analytical length residual **1.14 × 10⁻¹³ m**. Maximum position/tangent join residuals **1.42 × 10⁻¹⁴ m / 3.06 × 10⁻¹⁶**. |
| Open rounded route | Three straights and two 4 m-radius fillets with sweeps **+36.869898°** and **−36.869898°**. Total length **42.814675537013 m**. |
| Orbit, exit and hover | CW/CCW cases use one circle primitive for multiple laps. The canonical orbit-and-inspect fixture has one moving block of **370.575191894877 m** and a separate **8 s** hover boundary. |
| Stopped waypoints | Two straight blocks of **70.710678118655 m** separated by an explicit stop that permits reversal. Preserved **40 m** home-relative altitude. |
| Crossing | Unrestricted projection selected **115.044632383 m** progress on the nearer branch. A segment or progress window kept the projection at **37.442263245 m**, with **−3.328201177 m** cross-track error. |
| Projection robustness | Maximum excess over the dense bounded-arc oracle **0 m**. Across 1,000 deterministic wrapped racetrack queries, the distance and progress discrepancies against exhaustive lap enumeration were **0 m**. |
| Large registration offset | Shifting the rectangle by (+10⁹, −10⁹) m changed sampled positions by at most **7.52 × 10⁻⁸ m** after removing the translation. |

### Representative compiler diagnostics

| Geometry defect | Diagnostic | Example location |
|---|---|---|
| Pure vertical line | `degenerate_line` | `$.items[0]`, item `vertical` |
| Unresolvable radius | `invalid_arc` | `$.items[0]`, item `weak` |
| Near reversal | `near_reversal` | `$.items[0].vertices[1]`, item `bend` |
| Adjacent fillets consume more than a leg | `insufficient_fillet_space` | `$.items[0].vertices[2]`, item `bend` |
| Unsupported rounded altitude change | `rounded_altitude_unsupported` | `$.items[0].vertices[1][2]`, item `bend` |
| Disconnected or non-tangent join | `disconnected_segments` or `non_tangent_join` | `$.items[1]`, item `second` |
| Invalid closing position or tangent | `invalid_closed_seam` | `$.items[0]`, item `loop` |
| Closing altitude mismatch | `altitude_discontinuity` | `$.items[0]`, item `loop` |

## Geometric SVG evidence

The plans show authored points, joins, explicit and generated segment IDs, and traversal direction. The crossing marks the query and the projection onto the selected branch. The four SVGs were rendered and inspected as geometric diagnostics.

- [Rounded rectangle](vslam-mission-a2/rounded-rectangle.svg)
- [Explicit racetrack](vslam-mission-a2/explicit-racetrack.svg)
- [Open rounded route](vslam-mission-a2/open-rounded-route.svg)
- [Branch-aware crossing projection](vslam-mission-a2/crossing-projection.svg)

Regenerate with `PYTHONPATH=src/webot_package python3 tools/analysis/plot_mission_a2_geometry.py`.

## Regression and scope

**56 tests passed from package source** across 25 MISSION-A2 geometry tests, 19 MISSION-A1 contract tests and 12 FW-A1 aircraft model tests. The geometry suite uses an isolated Python import with site packages disabled and verifies compilation performs no implicit file reads. MISSION-A0's line/arc design and the A1 schema and interfaces were preserved. The A2 policy choices are constant altitude for rounded groups, explicit ownership at seams, and the position/tangent tolerance documented above.

Structural and capability validity remain MISSION-A1 checks. This slice establishes geometric validity only. Dynamic feasibility, path acquisition, finite roll and jerk response, terrain clearance, and runtime mission execution remain later gates. No Webots launch or ROS build ran.

**GO for MISSION-A3.** The fixed-wing follower can consume the verified path and bounded projection interfaces in a separate slice. Curvature jumps at line-to-arc joins must be handled by the later guidance and feasibility checks.

## Files created

- `src/webot_package/webot_package/mission_geometry.py`
- `src/webot_package/test/test_mission_geometry.py`
- `tools/analysis/plot_mission_a2_geometry.py`
- `docs/vslam-mission-a2-report.md`
- `docs/vslam-mission-a2/rounded-rectangle.svg`
- `docs/vslam-mission-a2/explicit-racetrack.svg`
- `docs/vslam-mission-a2/open-rounded-route.svg`
- `docs/vslam-mission-a2/crossing-projection.svg`
