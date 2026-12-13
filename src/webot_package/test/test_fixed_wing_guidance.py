"""Numerical acceptance and failure cases for the standalone fixed-wing follower."""

from dataclasses import replace
from math import atan, degrees, dist, isfinite, radians
from pathlib import Path
import subprocess
import sys
import unittest

from tools.analysis.validate_mission_a3a import (
    ACQUISITION_LIMIT_S, AIRCRAFT, ALTITUDE_RMS_M, CIRCUIT_MAX_M, CIRCUIT_RMS_M,
    ORBIT_RMS_M, STRAIGHT_RMS_M, Fixture, _entry, fixtures, line, make_mission, profile_at,
    simulate, summarize,
)
from webot_package.fixed_wing_guidance import GuidanceError, initialize, prepare, update
from webot_package.fixed_wing_model import GRAVITY, Command, step, trim_state
from webot_package.mission_contract import Item
from webot_package.mission_geometry import compile_mission


class FixedWingGuidanceTest(unittest.TestCase):
    """Exercise the original aircraft model in closed loop."""

    @classmethod
    def setUpClass(cls):
        """Run each deterministic fixture once for the acceptance assertions."""
        cls.fixtures = {fixture.name: fixture for fixture in fixtures()}
        cls.runs = {name: simulate(fixture) for name, fixture in cls.fixtures.items()}
        cls.metrics = {name: summarize(*run) for name, run in cls.runs.items()}

    def test_every_fixture_finishes_airborne_and_within_envelope(self):
        """Require bounded measured motion, positive speed and exactly one completion."""
        for name, (plan, rows) in self.runs.items():
            with self.subTest(fixture=name):
                final = rows[-1]
                self.assertEqual(final.progress.status, "complete", final.diagnostic)
                self.assertIsNone(final.command)
                self.assertEqual(final.progress.committed_s, plan.path.length)
                self.assertEqual(sum("mission_completed" in r.events for r in rows), 1)
                self.assertEqual(sum("path_acquired" in r.events for r in rows), 1)
                for prior, current in zip(rows, rows[1:]):
                    snapshot = current.tracking.snapshot
                    state = snapshot.state
                    self.assertTrue(all(isfinite(v) for v in state.position))
                    self.assertEqual(state.airspeed, plan.profile.speed.target_mps)
                    self.assertGreaterEqual(snapshot.stall_ratio + 1e-9, AIRCRAFT.stall_margin)
                    self.assertGreater(snapshot.effective_load, 0)
                    self.assertLessEqual(abs(state.bank), AIRCRAFT.max_bank + 1e-9)
                    self.assertLessEqual(abs(state.bank_rate), AIRCRAFT.max_bank_rate + 1e-9)
                    self.assertLessEqual(abs(state.flight_path_angle), AIRCRAFT.max_flight_path + 1e-9)
                    self.assertLessEqual(abs(snapshot.body_pitch_rate), AIRCRAFT.max_pitch_rate + 1e-9)
                    self.assertLessEqual(abs(snapshot.body_pitch - prior.tracking.snapshot.body_pitch),
                                         AIRCRAFT.step_s * AIRCRAFT.max_pitch_rate + 1e-9)
                    self.assertLessEqual(max(dist(a, b) for a, b in zip(
                        snapshot.orientation, prior.tracking.snapshot.orientation)), 0.02)
                    self.assertAlmostEqual(current.progress.time_s - prior.progress.time_s,
                                           AIRCRAFT.step_s, places=9)
                    delta = dist(current.progress.position, prior.progress.position)
                    self.assertAlmostEqual(delta, AIRCRAFT.step_s * state.airspeed, delta=1e-6)
                    self.assertGreaterEqual(current.progress.committed_s, prior.progress.committed_s)
                    self.assertLessEqual(current.progress.projected_s, current.progress.committed_s)
                dormant = update(plan, final.tracking.snapshot, final.progress)
                self.assertEqual(dormant.events, ())
                self.assertEqual(dormant.progress, final.progress)
                self.assertIsNone(dormant.command)

    def test_straight_acquisition_and_steady_state(self):
        """Capture from both sides with initial course pointing away from the line."""
        for name in ("straight", "straight-left", "straight-right"):
            with self.subTest(fixture=name):
                stats = self.metrics[name]
                self.assertLessEqual(stats["acquired_s"], ACQUISITION_LIMIT_S)
                self.assertLessEqual(stats["settled_cross_track_m"][0], STRAIGHT_RMS_M)
                self.assertLessEqual(stats["settled_course_deg"][0], 5.0)
                self.assertLessEqual(stats["altitude_m"][0], ALTITUDE_RMS_M)
        left, right = self.metrics["straight-left"], self.metrics["straight-right"]
        self.assertAlmostEqual(left["acquired_s"], right["acquired_s"])
        self.assertAlmostEqual(left["cross_track_m"][2], right["cross_track_m"][2], places=9)
        self.assertEqual(self.metrics["straight"]["cross_track_m"], (0, 0, 0))

    def test_orbit_tracking_bank_sign_and_laps(self):
        """Match analytic trim bank and hold radius with or without radial offset."""
        nominal = degrees(atan(15 ** 2 / (GRAVITY * 60)))
        for name, sign in (("orbit-left", -1), ("orbit-right", 1), ("orbit-offset", -1)):
            stats = self.metrics[name]
            self.assertLessEqual(stats["settled_cross_track_m"][0], ORBIT_RMS_M)
            self.assertAlmostEqual(stats["settled_bank_deg"], sign * nominal, delta=0.25)
            self.assertEqual(len(stats["laps"]), 2)
            self.assertGreater(stats["laps"][0], 15)
            plan, rows = self.runs[name]
            second_lap = [r for r in rows if r.progress.completed_laps == 1]
            self.assertTrue(all(r.progress.committed_s >= plan.path.one_lap_length for r in second_lap))

    def test_racetrack_rectangles_and_high_speed_circuit(self):
        """Meet the same circuit limits at all tested cruise speeds."""
        for name in ("racetrack", "rectangle-10", "rectangle-15", "rectangle-20", "circuit-25"):
            with self.subTest(fixture=name):
                path = self.runs[name][0].path
                stats = self.metrics[name]
                self.assertLessEqual(stats["cross_track_m"][0], CIRCUIT_RMS_M)
                self.assertLessEqual(stats["cross_track_m"][2], CIRCUIT_MAX_M)
                self.assertLessEqual(stats["altitude_m"][0], ALTITUDE_RMS_M)
                self.assertEqual(stats["transitions"], len(path.segments) * 2 - 1)
                self.assertEqual(len(stats["laps"]), 2)
                self.assertIsNotNone(stats["cross_track_by_phase_m"]["transition"])

    def test_altitude_variation(self):
        """Track explicit climb/descent and maintain effective-load headroom."""
        stats = self.metrics["altitude"]
        self.assertLessEqual(stats["altitude_m"][0], ALTITUDE_RMS_M)
        rows = self.runs["altitude"][1]
        gammas = [row.tracking.snapshot.state.flight_path_angle for row in rows]
        self.assertGreater(max(gammas), radians(3.5))
        self.assertLess(min(gammas), -radians(3.5))
        self.assertLess(stats["pitch_rate_deg_s"], 20.0)
        self.assertGreater(stats["load_range"][0], 0.9)
        self.assertGreaterEqual(stats["min_stall_ratio"], AIRCRAFT.stall_margin)

    def test_crossing_and_progress_evidence(self):
        """Track both branches and allow transitions only at directed gates."""
        plan, rows = self.runs["crossing"]
        crossing = [row for row in rows if dist(row.progress.position[:2], (0, 0)) <= 2]
        self.assertEqual({row.progress.segment for row in crossing}, {0, 4})
        first = next(row for row in crossing if row.progress.segment == 0)
        last = next(row for row in crossing if row.progress.segment == 4)
        self.assertGreater(last.progress.committed_s - first.progress.committed_s, 100)
        for name in ("crossing", "racetrack", "orbit-left"):
            plan, rows = self.runs[name]
            for a, b in zip(rows, rows[1:]):
                if any(event in b.events for event in ("segment_entered", "mission_completed")):
                    geometry = plan.path.sections[a.progress.section].segments[a.progress.segment].geometry
                    ref = geometry.evaluate(geometry.length)
                    signed_before = sum((a.progress.position[i] - ref.position[i]) * ref.tangent[i]
                                        for i in range(2))
                    signed_after = sum((b.progress.position[i] - ref.position[i]) * ref.tangent[i]
                                       for i in range(2))
                    self.assertLess(signed_before, 0.0)
                    self.assertGreaterEqual(signed_after, 0.0)
        # Orbit starts on the same XY point as its finish, with no lap event.
        orbit = self.runs["orbit-left"][1]
        self.assertNotIn("lap_completed", orbit[0].events)
        self.assertEqual(orbit[0].progress.completed_laps, 0)

    def test_feasibility_diagnostics(self):
        """Reject excessive bank, stall reserve, grade and profile conflicts."""
        rectangle = compile_mission(self.fixtures["rectangle-15"].mission)
        with self.assertRaisesRegex(GuidanceError, "turn_infeasible") as caught:
            prepare(rectangle, profile_at(25), AIRCRAFT)
        self.assertEqual(caught.exception.diagnostic.item_id, "loop")
        with self.assertRaisesRegex(GuidanceError, "turn_infeasible"):
            prepare(rectangle, profile_at(10), replace(AIRCRAFT, stall_speed=8.3))
        with self.assertRaisesRegex(GuidanceError, "invalid_airspeed"):
            prepare(rectangle, profile_at(9), AIRCRAFT)
        with self.assertRaisesRegex(GuidanceError, "invalid_airspeed"):
            profile = profile_at(15)
            prepare(rectangle, replace(profile, speed=replace(profile.speed, max_mps=14)), AIRCRAFT)
        with self.assertRaisesRegex(GuidanceError, "unsupported_profile.*terminal"):
            prepare(rectangle, replace(profile_at(15), terminal="hold"), AIRCRAFT)
        steep = make_mission("steep", line("climb", (0, 0, 60), (100, 0, 90)))
        with self.assertRaisesRegex(GuidanceError, "grade_infeasible"):
            prepare(compile_mission(steep), profile_at(15), AIRCRAFT)

    def test_rejects_stationary_actions_and_waypoint_gates(self):
        """A homogeneous moving block is required and no authored boundary is ignored."""
        approach = line("in", (0, 0, 60), (50, 0, 60))
        for item in (
            Item("wait", "hover", (("at", (50, 0, 60)), ("seconds", 2))),
            Item("stop", "waypoint", (("enu", (50, 0, 60)), ("arrival", "stop"))),
            Item("gate", "waypoint", (("enu", (50, 0, 60)), ("arrival", "fly_through"))),
        ):
            with self.subTest(item=item.id), self.assertRaises(GuidanceError) as caught:
                prepare(compile_mission(make_mission("blocked", approach, item)), profile_at(15), AIRCRAFT)
            self.assertEqual(caught.exception.diagnostic.item_id, item.id)

    def test_invalid_entry_snapshot_and_cursor(self):
        """Report invalid or stuck inputs and emit failure once."""
        plan = self.runs["straight"][0]
        initial = _entry(plan)
        for state, code in (
            (replace(initial, airspeed=float("nan")), "invalid_initial_state"),
            (replace(initial, air_course=radians(85)), "entry_outside_capture"),
            (replace(initial, position=(0, 0, 200)), "entry_outside_capture"),
            (replace(initial, airspeed=17), "initial_speed_exceeds_maximum"),
        ):
            with self.subTest(code=code), self.assertRaisesRegex(GuidanceError, code):
                initialize(plan, state)
        first = initialize(plan, initial)
        snapshot = step(AIRCRAFT, initial, first.command)
        for previous, measured, code in (
            (first.progress, first.tracking.snapshot, "invalid_progress_input"),
            (replace(first.progress, committed_s=float("nan")), snapshot, "invalid_progress_input"),
            (replace(first.progress, section=99), snapshot, "invalid_progress"),
            (replace(first.progress, completed_laps=400), snapshot, "invalid_progress"),
            (first.progress, replace(snapshot, ground_course=float("inf")), "invalid_progress_input"),
            (first.progress, replace(snapshot, stall_margin_ok=False), "aircraft_envelope"),
        ):
            with self.subTest(code=code):
                failed = update(plan, measured, previous)
                self.assertIsNone(failed.command)
                self.assertEqual(failed.progress.status, "failed")
                self.assertEqual(failed.diagnostic.code, code)
                self.assertEqual(update(plan, snapshot, failed.progress).events, ())

    def test_deterministic_replay_and_geometry_immutability(self):
        """Replay perturbed entry and repeated laps, including every event."""
        for name in ("straight-left", "orbit-left"):
            fixture = self.fixtures[name]
            plan, original = self.runs[name]
            before = compile_mission(fixture.mission)
            new_plan, replay = simulate(fixture)
            self.assertEqual(new_plan, plan)
            self.assertEqual(replay, original)
            self.assertEqual(before.paths[0], plan.path)
            self.assertEqual(before, compile_mission(fixture.mission))

    def test_capture_can_fail_in_flight_without_pose_reassignment(self):
        """Leave the corridor under a combined entry perturbation and stop guidance."""
        source = self.fixtures["straight"]
        fixture = Fixture("outside_dynamic_capture", source.mission, 15.0, 14.0, 38.0)
        _, rows = simulate(fixture)
        failed = rows[-1]
        self.assertEqual(failed.progress.status, "failed")
        self.assertEqual(failed.diagnostic.code, "tracking_lost")
        self.assertIsNone(failed.command)
        self.assertEqual(failed.tracking.snapshot.state.airspeed, 15.0)
        self.assertGreater(failed.tracking.projection.distance, 22.0)

    def test_model_motion_is_owned_by_original_step_interface(self):
        """Start at the supplied model pose and change only through FW-A1 commands."""
        plan = self.runs["straight"][0]
        initial = trim_state(AIRCRAFT, position=(0, 0, 60))
        first = initialize(plan, initial)
        self.assertEqual(first.tracking.snapshot.state, initial)
        self.assertEqual(first.command, Command())
        snapshot = step(AIRCRAFT, initial, first.command)
        next_decision = update(plan, snapshot, first.progress)
        self.assertEqual(next_decision.tracking.snapshot, snapshot)

    def test_standalone_stdlib_import(self):
        """Import with environment and site packages disabled."""
        package = Path(__file__).resolve().parents[1]
        subprocess.run([
            sys.executable, "-B", "-I", "-S", "-c",
            "import sys; sys.path.insert(0, sys.argv[1]); "
            "import webot_package.fixed_wing_guidance; "
            "assert not {'controller','rclpy','numpy','yaml'}.intersection(sys.modules)",
            str(package),
        ], check=True)
