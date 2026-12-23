"""Analytic and canonical tests for the common spatial path compiler."""

from dataclasses import FrozenInstanceError
import json
from math import cos, dist, floor, hypot, nextafter, pi, radians, sin, sqrt, tau
from pathlib import Path as FilePath
from random import Random
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from test_mission_contract import EXAMPLES, FW, MC, _profile
from webot_package.mission_contract import Frame, Item, Mission, load_mission, validate_semantics
from webot_package.mission_geometry import Arc, Boundary, GeometryError, Line, compile_mission


PACKAGE = FilePath(__file__).resolve().parents[1]
TOL = 1e-10


def fixture(name):
    """Load a canonical authored mission from MISSION-A1."""
    return load_mission(EXAMPLES / f"{name}.mission.json")


def route(*items):
    """Create a normalized mission fixture with the V1 loader."""
    data = {"schema_version": 1, "id": "case",
            "frame": {"registration": "test-enu", "altitude": "world_up"}, "items": items}
    with TemporaryDirectory() as directory:
        file = FilePath(directory) / "mission.json"
        file.write_text(json.dumps(data), encoding="utf-8")
        return load_mission(file)


def rounding(vertices, radius=2, closed=False, laps=1):
    """Return an authored rounded waypoint item."""
    return {"id": "bend", "type": "rounded_waypoints", "closed": closed,
            "laps": laps, "radius_m": radius, "vertices": vertices}


def line(item_id, start, end):
    """Return an authored line item."""
    return {"id": item_id, "type": "line", "from": start, "to": end}


def waypoint(item_id, position, arrival="fly_through"):
    """Return an authored waypoint item."""
    return {"id": item_id, "type": "waypoint", "enu": position, "arrival": arrival}


def orbit(direction="ccw", laps=3, phase=37):
    """Return an authored orbit item."""
    return {"id": "circle", "type": "orbit", "center_xy": [12, -5], "radius_m": 6,
            "start_deg": phase, "direction": direction, "laps": laps, "z_m": 70}


class MissionGeometryTest(unittest.TestCase):
    """Verify geometric correctness independently of aircraft implementation."""

    def assert_close(self, a, b, tolerance=TOL):
        """Check vector distance."""
        self.assertLessEqual(dist(a, b), tolerance)

    def assert_error(self, mission, code, item, path):
        """Check stable source-aware geometry rejection."""
        with self.assertRaises(GeometryError) as caught:
            compile_mission(mission)
        diagnostic = caught.exception.diagnostic
        self.assertEqual((diagnostic.code, diagnostic.item_id, diagnostic.path), (code, item, path))

    def assert_joins(self, path):
        """Measure residuals at primitive joins, including a closed seam."""
        links = list(zip(path.segments, path.segments[1:]))
        if path.closed:
            links.append((path.segments[-1], path.segments[0]))
        position_error, tangent_error = 0.0, 0.0
        for left, right in links:
            end = left.geometry.evaluate(left.length)
            start = right.geometry.evaluate(0)
            position_error = max(position_error, dist(end.position, start.position))
            tangent_error = max(tangent_error, dist(end.tangent, start.tangent))
        self.assertLessEqual(position_error, TOL)
        self.assertLessEqual(tangent_error, TOL)
        return position_error, tangent_error

    def test_line_interpolation_and_projection(self):
        """Check horizontal length, endpoint grade and bounded projection."""
        segment = Line((0, 0, 60), (12, 16, 65))
        self.assertEqual(segment.length, 20)
        sample = segment.evaluate(10)
        self.assertEqual(sample.position, (6, 8, 62.5))
        self.assertEqual(sample.tangent, (0.6, 0.8))
        self.assertEqual(hypot(*sample.tangent), 1)
        self.assertEqual((sample.curvature, sample.dz_ds), (0, 0.25))
        self.assertAlmostEqual(segment.project((4.4, 9.2)), 10)
        self.assertEqual(segment.project((4.4, 9.2), bounds=(12, 15)), 12)
        self.assertEqual(segment.project((-3, -4)), 0)
        self.assertEqual(segment.project((24, 32)), 20)

    def test_arc_orientation_length_altitude_and_projection(self):
        """Check both directions, endpoint accuracy and linear altitude."""
        for sign in (-1, 1):
            with self.subTest(sign=sign):
                arc = Arc((3, 4), 5, 0, sign * pi / 2, 20, 25)
                self.assertAlmostEqual(arc.length, 5 * pi / 2)
                start, mid, end = (arc.evaluate(s) for s in (0, arc.length / 2, arc.length))
                self.assert_close(start.position, (8, 4, 20))
                self.assert_close(end.position, (3, 4 + 5 * sign, 25))
                self.assert_close(start.tangent, (0, sign))
                self.assert_close(end.tangent, (-1, 0))
                self.assertAlmostEqual(mid.curvature, sign / 5)
                self.assertEqual(mid.altitude, 22.5)
                self.assertAlmostEqual(mid.dz_ds, 5 / arc.length)
                self.assertAlmostEqual(arc.project((10, 4 + 7 * sign)), arc.length / 2)
                self.assertAlmostEqual(arc.project((3, 4 + 7 * sign)), arc.length)
                self.assertAlmostEqual(arc.project((10, 4 - 2 * sign)), 0)

    def test_arc_wrap_center_and_deterministic_ties(self):
        """Resolve outside-sweep points and radial ambiguity deterministically."""
        arc = Arc((0, 0), 30, radians(350), radians(30), 10, 10)
        self.assertAlmostEqual(arc.project((35, 0)), 30 * radians(10))
        self.assertAlmostEqual(arc.project((35, 0), bounds=(8, 12)), 8)
        self.assertEqual(arc.project((0, 0), bounds=(1, 2)), 1)
        self.assertEqual(arc.project((1e-10, -1e-10)), 0)
        quarter = Arc((0, 0), 5, 0, pi / 2, 3, 3)
        self.assertEqual(quarter.project((-5, -5)), 0)
        circle = Arc((1, 2), 5, radians(37), tau, 3, 3)
        self.assertEqual(circle.project(circle.evaluate(0).position[:2]), 0)

    def test_arc_projection_matches_dense_bounded_oracle(self):
        """Validate bounded arc projection against a deterministic dense sample."""
        worst = 0.0
        for sign in (-1, 1):
            arc = Arc((-7, 11), 42, radians(340), sign * radians(260), 0, 1)
            lo, hi = 0.14 * arc.length, 0.91 * arc.length
            grid = [arc.evaluate(lo + (hi - lo) * index / 1200).position[:2]
                    for index in range(1200)]
            grid.append(arc.evaluate(hi).position[:2])
            for angle in range(0, 360, 11):
                point = (-7 + 55 * cos(radians(angle)), 11 + 55 * sin(radians(angle)))
                closest = arc.evaluate(arc.project(point, bounds=(lo, hi))).position[:2]
                excess = dist(point, closest) - min(dist(point, candidate) for candidate in grid)
                worst = max(worst, excess)
        self.assertLessEqual(worst, TOL)
        print(f"bounded arc projection: max excess over dense oracle {worst:.12g} m")

    def test_canonical_rectangle_profile_invariance_and_joins(self):
        """Preserve seam, turn space, lap length, and platform independence."""
        authored = fixture("earth-rectangle")
        compiled = compile_mission(authored)
        (path,) = compiled.paths
        self.assertEqual(compiled.frame, authored.frame)
        self.assertEqual((path.closed, path.lap_count, len(path.segments)), (True, 2, 8))
        self.assert_close([s.length for s in path.segments if isinstance(s.geometry, Line)],
                          (110, 70, 110, 70))
        self.assertTrue(all(s.geometry.radius == 65 for s in path.segments if isinstance(s.geometry, Arc)))
        expected = 360 + 130 * pi
        self.assertAlmostEqual(path.one_lap_length, expected, delta=TOL)
        self.assertAlmostEqual(path.length, 2 * expected, delta=TOL)
        self.assert_close(path.evaluate(0).position, (-55, -100, 60))
        self.assert_close(path.evaluate(0).tangent, (1, 0))
        self.assertEqual({s.source_item_id for s in path.segments}, {"loop"})
        residuals = self.assert_joins(path)
        for profile_name, caps in (("mc-fixed", MC), ("mc-forward", MC), ("fw-forward", FW)):
            self.assertEqual(validate_semantics(authored, _profile(profile_name), caps), ())
            self.assertEqual(compile_mission(authored), compiled)
        self.assertEqual(authored, fixture("earth-rectangle"))
        self.assertEqual(len({s.id for s in path.segments}), 8)
        print(f"rectangle: {path.one_lap_length:.12f} m/lap, {path.length:.12f} m total, "
              f"length residual={abs(path.one_lap_length - expected):.12g} m, "
              f"join position/tangent={residuals}")

    def test_canonical_racetrack_and_segment_lookup(self):
        """Resolve a join using the following segment and preserve source item identity."""
        (path,) = compile_mission(fixture("earth-racetrack")).paths
        expected = 360 + 120 * pi
        self.assertAlmostEqual(path.one_lap_length, expected, delta=TOL)
        self.assertEqual(len(path.segments), 4)
        self.assertEqual(path.lap_count, 2)
        at_join = path.evaluate(180)
        self.assertEqual((at_join.source_item_id, at_join.segment_s, at_join.s),
                         ("east-turn", 0.0, 180.0))
        self.assertIn(".segments[1]", at_join.segment_id)
        for query in (180, path.one_lap_length + 180):
            self.assertEqual(path.evaluate(query).source_item_id, "east-turn")
        self.assertEqual(path.lookahead(179, 2).source_item_id, "east-turn")
        self.assertAlmostEqual(path.lookahead(179, 2).segment_s, 1)
        residuals = self.assert_joins(path)
        print(f"racetrack: {path.one_lap_length:.12f} m/lap, {path.length:.12f} m total, "
              f"length residual={abs(path.one_lap_length - expected):.12g} m, "
              f"join position/tangent={residuals}")

    def test_closed_seam_finite_and_wrapped_lookahead(self):
        """Keep finite endpoint ownership separate from wrapped continuation."""
        (path,) = compile_mission(fixture("earth-rectangle")).paths
        period = path.one_lap_length
        entry = path.evaluate(0)
        seam = path.lookahead(period - 1, 1)
        final = path.evaluate(path.length)
        wrapped = path.evaluate(path.length, wrap=True)
        self.assertEqual((seam.segment_id, seam.lap_index, seam.wrapped_s), (entry.segment_id, 1, 0))
        self.assertEqual(path.evaluate(nextafter(period, 0)).lap_index, 0)
        self.assertEqual((final.segment_id, final.lap_index, final.wrapped_s),
                         (path.segments[-1].id, 1, 0))
        self.assertGreater(final.curvature, 0)
        self.assertEqual((wrapped.segment_id, wrapped.lap_index, wrapped.wrapped_s),
                         (entry.segment_id, 2, 0))
        self.assert_close(final.position, wrapped.position)
        self.assertAlmostEqual(path.lookahead(path.length - 2, 5, wrap=True).wrapped_s, 3)
        self.assertEqual(path.lookahead(path.length - 2, 5), final)
        self.assertEqual(path.evaluate(-1, wrap=True).lap_index, -1)
        for value in (-1, path.length + 1, float("nan")):
            with self.subTest(value=value), self.assertRaises(ValueError):
                path.evaluate(value)

    def test_orbit_heading_direction_and_laps(self):
        """Use one primitive for multiple completed revolutions."""
        for direction, sign in (("ccw", 1), ("cw", -1)):
            (path,) = compile_mission(route(orbit(direction))).paths
            period = tau * 6
            self.assertEqual((len(path.segments), path.lap_count), (1, 3))
            self.assertEqual(path.length, period * 3)
            start = path.evaluate(0)
            angle = radians(37)
            self.assert_close(start.position, (12 + 6 * cos(angle), -5 + 6 * sin(angle), 70))
            self.assert_close(start.tangent, (-sign * sin(angle), sign * cos(angle)))
            self.assertAlmostEqual(start.curvature, sign / 6)
            self.assert_close(start.position, path.evaluate(period).position)
            moved = path.evaluate(2 * period + 5)
            self.assertEqual(moved.lap_index, 2)
            self.assertAlmostEqual(moved.wrapped_s, 5)
            self.assertEqual(moved.s, 2 * period + 5)
            self.assert_close(path.evaluate(3 * period).position, start.position)

    def test_rounded_left_right_and_nonorthogonal(self):
        """Check tangent trims and signs on open routes."""
        for sign, turn in ((1, pi / 2), (-1, pi / 2), (1, pi / 3)):
            end = (20 + 20 * cos(turn), sign * 20 * sin(turn), 60)
            (path,) = compile_mission(route(
                rounding([(0, 0, 60), (20, 0, 60), end], radius=5)
            )).paths
            trim = 5 * sin(turn / 2) / cos(turn / 2)
            self.assertEqual(len(path.segments), 3)
            curve = path.segments[1].geometry
            self.assertIsInstance(curve, Arc)
            self.assertAlmostEqual(curve.sweep, sign * turn)
            self.assertAlmostEqual(path.segments[0].length, 20 - trim)
            self.assertAlmostEqual(path.segments[2].length, 20 - trim)
            self.assert_close(curve.evaluate(0).position, (20 - trim, 0, 60))
            self.assert_joins(path)

    def test_collinear_and_exact_touch_fillet_cases(self):
        """Keep authored collinear legs and omit exactly consumed lengths."""
        for deviation in (0, 1e-9):
            (path,) = compile_mission(route(rounding(
                [(0, 0, 60), (10, 0, 60), (20, deviation, 60)]
            ))).paths
            self.assertTrue(all(isinstance(s.geometry, Line) for s in path.segments))
            self.assert_close(path.segments[0].geometry.end, (10, 0, 60))
        (touch,) = compile_mission(route(rounding(
            [(0, 0, 60), (10, 0, 60), (10, 10, 60), (0, 10, 60)], 5
        ))).paths
        self.assertEqual([type(s.geometry) for s in touch.segments], [Line, Arc, Arc, Line])
        self.assert_joins(touch)

    def test_invalid_rounded_inputs(self):
        """Identify coincident vertices, near reversals, trims, and altitude."""
        cases = (
            (rounding([(0, 0, 60), (0, 0, 60), (10, 0, 60)]),
             "degenerate_line", "$.items[0].vertices[1]"),
            (rounding([(0, 0, 60), (10, 0, 60), (1, 1e-8, 60)]),
             "near_reversal", "$.items[0].vertices[1]"),
            (rounding([(0, 0, 60), (4, 0, 60), (4, 30, 60)], 5),
             "insufficient_fillet_space", "$.items[0].vertices[1]"),
            (rounding([(0, 0, 60), (10, 0, 60), (10, 10, 60), (0, 10, 60)], 6),
             "insufficient_fillet_space", "$.items[0].vertices[2]"),
            (rounding([(0, 0, 60), (10, 0, 61), (10, 10, 60)]),
             "rounded_altitude_unsupported", "$.items[0].vertices[1][2]"),
        )
        for item, code, path in cases:
            with self.subTest(code=code):
                self.assert_error(route(item), code, "bend", path)

    def test_invalid_primitives_and_composite_joins(self):
        """Reject vertical lines and breaks in position, tangent or altitude."""
        self.assert_error(route(line("vertical", [0, 0, 60], [0, 0, 61])),
                          "degenerate_line", "vertical", "$.items[0]")
        item = {"id": "weak", "type": "arc", "center_xy": [0, 0], "radius_m": 1e-50,
                "start_deg": 0, "sweep_deg": 90, "z_m": [60, 60]}
        self.assert_error(route(item), "invalid_arc", "weak", "$.items[0]")
        first = line("first", [0, 0, 60], [10, 0, 61])
        for start, end, code in (
            ([11, 0, 61], [20, 0, 61], "disconnected_segments"),
            ([10, 0, 62], [20, 0, 62], "altitude_discontinuity"),
            ([10, 0, 61], [10, 10, 61], "non_tangent_join"),
        ):
            with self.subTest(code=code):
                self.assert_error(route(first, line("second", start, end)), code, "second", "$.items[1]")

    def test_invalid_seam_and_seam_altitude(self):
        """Diagnose closing joins, preserving the parent circuit ID."""
        first = line("one", [0, 0, 60], [10, 0, 60])
        second = line("two", [10, 0, 60], [20, 0, 60])
        loop = {"id": "loop", "type": "circuit", "laps": 2, "segments": [first, second]}
        self.assert_error(route(loop), "invalid_closed_seam", "loop", "$.items[0]")
        circular = {"id": "curve1", "type": "arc", "center_xy": [0, 0], "radius_m": 5,
                    "start_deg": 0, "sweep_deg": 180, "z_m": [60, 61]}
        tail = dict(circular, id="curve2", start_deg=180, z_m=[61, 62])
        self.assert_error(route(dict(loop, segments=[circular, tail])),
                          "altitude_discontinuity", "loop", "$.items[0]")
        before = line("approach", [5, 0, 60], [10, 0, 60])
        around = dict(circular, center_xy=[10, 5], start_deg=-90, sweep_deg=270, z_m=[60, 60])
        after = line("exit", [5, 5, 60], [5, 0, 60])
        self.assert_error(route(dict(loop, segments=[before, around, after])),
                          "invalid_closed_seam", "loop", "$.items[0]")

    def test_connected_altitude_change_and_gradient_boundary(self):
        """Keep height continuous across a join where grade changes."""
        first = line("first", [0, 0, 20], [10, 0, 24])
        second = {"id": "second", "type": "arc", "center_xy": [10, 5], "radius_m": 5,
                  "start_deg": -90, "sweep_deg": 90, "z_m": [24, 30]}
        (path,) = compile_mission(route(first, second)).paths
        self.assert_joins(path)
        self.assertEqual(path.evaluate(10).altitude, 24)
        self.assertAlmostEqual(path.evaluate(10).dz_ds, 6 / (5 * pi / 2))
        self.assertAlmostEqual(path.evaluate(9).dz_ds, 0.4)
        self.assertEqual(path.evaluate(path.length).altitude, 30)

    def test_projection_sign_and_endpoint_distance(self):
        """Distinguish left/right cross-track from endpoint distance."""
        (path,) = compile_mission(route(line("east", [0, 0, 1], [10, 0, 2]))).paths
        left = path.project((4, 3))
        right = path.project((4, -3))
        self.assertEqual((left.sample.s, left.cross_track, left.distance), (4, 3, 3))
        self.assertEqual((right.sample.s, right.cross_track, right.distance), (4, -3, 3))
        endpoint = path.project((13, 4))
        self.assertEqual((endpoint.sample.s, endpoint.cross_track, endpoint.distance), (10, 4, 5))
        with self.assertRaises(ValueError):
            path.project((4, 3), segment_ids={"missing"})

    def test_crossing_projection_stays_on_selected_branch(self):
        """Restrict projection by segment and by a reachable progress window."""
        (path,) = compile_mission(route(rounding(
            [(-30, -20, 60), (30, 20, 60), (-30, 20, 60), (30, -20, 60)], radius=7
        ))).paths
        query = (3, -2)
        unrestricted = path.project(query)
        early = path.segments[0]
        bounded = path.project(query, bounds=(0, early.length))
        self.assertEqual(path.project(query, segment_ids={early.id}), bounded)
        self.assertEqual(bounded.sample.segment_id, early.id)
        self.assertGreater(unrestricted.sample.s, bounded.sample.s + 50)
        self.assertLess(unrestricted.distance, TOL)
        self.assertAlmostEqual(bounded.distance, 12 / sqrt(13))
        self.assertEqual(path.project((0, 0)).sample.segment_id, early.id)
        print(f"crossing: global/selected s={unrestricted.sample.s:.9f}/{bounded.sample.s:.9f} m, "
              f"selected cross-track={bounded.cross_track:.9f} m")

    def test_closed_projection_window_crosses_seam(self):
        """Return unwrapped progress near the requested lap, including at ties."""
        (path,) = compile_mission(route(orbit(laps=2))).paths
        period = path.one_lap_length
        sample = path.evaluate(period + 0.7)
        hit = path.project(sample.position[:2], bounds=(period - 1, period + 1))
        self.assertAlmostEqual(hit.sample.s, period + 0.7, delta=TOL)
        self.assertEqual(hit.sample.lap_index, 1)
        self.assertLess(hit.distance, TOL)
        before = path.evaluate(-0.6, wrap=True)
        hit = path.project(before.position[:2], bounds=(-1, 1), wrap=True)
        self.assertAlmostEqual(hit.sample.s, -0.6, delta=TOL)
        center = path.project((12, -5), bounds=(period - 0.5, period + 0.5))
        self.assertAlmostEqual(center.sample.s, period - 0.5, delta=TOL)
        seam = path.project(path.evaluate(0).position[:2], bounds=(period, period))
        self.assertEqual(seam.sample.s, period)
        self.assertLess(seam.distance, TOL)

    def test_large_lap_repeat_stores_one_copy_and_projects(self):
        """Allow a distant projection window without expanding repeated geometry."""
        (path,) = compile_mission(route(orbit(laps=1000000))).paths
        self.assertEqual(len(path.segments), 1)
        start = 999999 * path.one_lap_length
        phase = 3.5
        target = path.evaluate(start + phase)
        hit = path.project(target.position[:2], bounds=(start + 2, start + 4))
        self.assertAlmostEqual(hit.sample.s, start + phase, delta=1e-7)
        self.assertAlmostEqual(path.project(target.position[:2]).sample.s, phase, delta=1e-7)

    def test_repeated_projection_agrees_with_exhaustive_lap_search(self):
        """Compare the constant-work lap search with explicit enumeration."""
        random = Random(124)
        (path,) = compile_mission(fixture("earth-racetrack")).paths
        (section,) = path.sections
        period = section.one_lap_length
        max_error = 0.0
        for _ in range(1000):
            lo = random.uniform(-5 * period, 5 * period)
            hi = lo + random.uniform(0, 8 * period)
            point = (random.uniform(-250, 250), random.uniform(-100, 100))
            result = path.project(point, bounds=(lo, hi), wrap=True)
            expected = []
            for lap in range(floor(lo / period), floor(hi / period) + 1):
                for start, segment in zip(section.offsets, section.segments):
                    offset = lap * period + start
                    lower, upper = max(0, lo - offset), min(segment.length, hi - offset)
                    if lower <= upper:
                        s = segment.geometry.project(point, bounds=(lower, upper))
                        ref = segment.geometry.evaluate(s).position
                        expected.append((dist(ref[:2], point), s + offset))
            distance = min(candidate[0] for candidate in expected)
            progress = min(s for d, s in expected if d - distance <= 1e-8)
            max_error = max(max_error, abs(result.distance - distance), abs(result.sample.s - progress))
        self.assertLessEqual(max_error, 1e-8)
        print(f"1000 bounded racetrack queries vs exhaustive visits: max error={max_error:.12g} m")

    def test_orbit_exit_hover_and_repeat_section(self):
        """Keep orbit and exit tangent together and hover separate."""
        compiled = compile_mission(fixture("orbit-and-inspect"))
        path, hover = compiled.entries
        self.assertEqual((hover.kind, hover.seconds, hover.position), ("hover", 8, (25, -55, 60)))
        self.assertFalse(path.closed)
        self.assertIsNone(path.lap_count)
        self.assertEqual(len(path.segments), 2)
        arc_length = 55 * tau
        self.assertAlmostEqual(path.sections[0].one_lap_length, arc_length)
        after = path.lookahead(arc_length - 1, 2)
        self.assertEqual(after.source_item_id, "exit")
        self.assert_close(after.position, (1, -55, 60))
        self.assert_joins(path)

        repeated = orbit(laps=2, phase=-90)
        (path,) = compile_mission(route(repeated, line("leave", [12, -11, 70], [20, -11, 70]))).paths
        self.assertEqual(len(path.segments), 2)
        self.assertAlmostEqual(path.length, 2 * tau * 6 + 8)
        self.assertEqual(path.evaluate(2 * tau * 6 + 1).source_item_id, "leave")

    def test_stops_reverse_direction_and_preserve_home_datum(self):
        """Split into moving blocks and preserve authored stop boundaries."""
        compiled = compile_mission(fixture("stopped-out-and-back"))
        self.assertEqual(compiled.frame, Frame("earth-home", "home_relative_up"))
        a, out, b, back, c = compiled.entries
        self.assertEqual([boundary.kind for boundary in (a, b, c)], ["stop"] * 3)
        self.assertEqual(out.evaluate(0).altitude, 40)
        self.assertAlmostEqual(out.length, sqrt(5000))
        self.assertAlmostEqual(back.length, out.length)
        t1, t2 = out.evaluate(out.length).tangent, back.evaluate(0).tangent
        self.assert_close(t1, tuple(-component for component in t2))
        self.assertEqual((out.segments[0].from_item_id, out.segments[0].source_item_id), ("start", "out"))

    def test_fly_through_preserved_without_breaking_moving_block(self):
        """Carry waypoint identity at exact progress and keep both endpoint markers."""
        mission = route(waypoint("start", [0, 0, 60]), waypoint("middle", [10, 0, 60]),
                        waypoint("end", [20, 0, 60]))
        (path,) = compile_mission(mission).entries
        self.assertEqual([(m.s, m.boundary.item_id) for m in path.markers],
                         [(0, "start"), (10, "middle"), (20, "end")])
        self.assertEqual(len(path.segments), 2)
        turn = route(waypoint("start", [0, 0, 60]), waypoint("middle", [10, 0, 60]),
                     waypoint("end", [10, 10, 60]))
        self.assert_error(turn, "non_tangent_join", "end", "$.items[2]")
        through = route(line("in", [0, 0, 60], [10, 0, 60]), waypoint("gate", [9, 0, 60]))
        self.assert_error(through, "disconnected_segments", "gate", "$.items[1]")

    def test_standalone_actions_and_deferred_item(self):
        """Retain authored boundaries with no artificial movement."""
        for item in (waypoint("a", [0, 0, 60]), waypoint("a", [0, 0, 60], "stop"),
                     {"id": "a", "type": "hover", "at": [0, 0, 60], "seconds": 4}):
            compiled = compile_mission(route(item))
            self.assertEqual(compiled.paths, ())
            self.assertIsInstance(compiled.entries[0], Boundary)
        self.assert_error(fixture("deferred-vtol-example"), "unsupported_geometry",
                          "transition-out", "$.items[1].type")

    def test_immutability_and_standalone_import(self):
        """Run with site packages disabled and verify frozen geometry."""
        compiled = compile_mission(fixture("earth-rectangle"))
        with self.assertRaises(FrozenInstanceError):
            compiled.paths[0].segments[0].geometry.end = (0, 0, 0)
        self.assertEqual(compiled, compile_mission(fixture("earth-rectangle")))
        authored = fixture("earth-rectangle")
        with patch.object(FilePath, "read_text", side_effect=AssertionError("unexpected file read")):
            self.assertEqual(compile_mission(authored), compiled)
        program = (
            "import sys; sys.path.insert(0, sys.argv[1]); "
            "from webot_package.mission_geometry import compile_mission; "
            "from webot_package.mission_contract import load_mission; "
            "assert compile_mission(load_mission(sys.argv[2])).paths[0].lap_count == 2; "
            "assert not {'rclpy','controller','numpy','yaml'}.intersection(sys.modules)"
        )
        subprocess.run([sys.executable, "-B", "-I", "-S", "-c", program, str(PACKAGE),
                        str(EXAMPLES / "earth-rectangle.mission.json")], check=True)

    def test_large_translation_preserves_metric_geometry(self):
        """Use tolerances appropriate to a large ENU registration offset."""
        shift = (1e9, -1e9, 0.0)
        region = [(-120, -100, 60), (120, -100, 60), (120, 100, 60), (-120, 100, 60)]
        moved = [tuple(a + b for a, b in zip(vertex, shift)) for vertex in region]
        (path,) = compile_mission(route(rounding(moved, 65, True, 2))).paths
        expected = compile_mission(fixture("earth-rectangle")).paths[0]
        self.assertAlmostEqual(path.length, expected.length, delta=5e-7)
        max_error = 0.0
        for s in range(0, int(expected.length), 7):
            original = expected.evaluate(s).position
            translated = tuple(a - b for a, b in zip(path.evaluate(s).position, shift))
            max_error = max(max_error, dist(original, translated))
        self.assertLessEqual(max_error, 5e-7)
        print(f"large translation: max reference position residual={max_error:.12g} m")
