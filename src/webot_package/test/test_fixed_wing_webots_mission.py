"""Preflight and mission boundary checks without a Webots dependency."""

import io
import json
from pathlib import Path
from math import pi
import tempfile
import unittest
from unittest.mock import Mock, patch

from webot_package import fixed_wing_webots as adapter
from webot_package.fixed_wing_mission import WORLD_ROOT, load_run
from webot_package.fixed_wing_model import Config


ROOT = WORLD_ROOT.parents[2]
EXAMPLES = ROOT / "docs/contracts/examples"
EVIDENCE = ROOT / "docs/fixtures/vslam-mission-a3b"
WORLD = WORLD_ROOT / "earth_aerial.wbt"
PROFILE = EXAMPLES / "fw-forward.profile.json"
RECTANGLE = EXAMPLES / "earth-rectangle.mission.json"


class TemporaryCase(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.directory = Path(temp.name)
        self.log = self.directory / "out.jsonl"

class MissionLaunchTests(TemporaryCase):
    def reject(self, options, message):
        stderr = io.StringIO()
        with patch("sys.argv", ["launcher", "--log", str(self.log), *map(str, options)]), \
                patch("sys.stderr", stderr), patch.object(adapter.subprocess, "Popen") as launch:
            with self.assertRaises(SystemExit) as result:
                adapter.main()
        self.assertEqual(result.exception.code, 2)
        self.assertIn(message, stderr.getvalue())
        launch.assert_not_called()
        self.assertFalse(self.log.exists())

    def test_mode_option_conflicts(self):
        self.reject(["--mission", RECTANGLE], "supplied together")
        self.reject(["--profile", PROFILE], "supplied together")
        self.reject(["--fixture", "east", "--mission", RECTANGLE], "not allowed")
        self.reject(["--mission", RECTANGLE, "--profile", PROFILE, "--config", PROFILE], "fixture-only")

    def test_bad_mission_combinations(self):
        for mission, profile, message in (
            (RECTANGLE, EVIDENCE / "fw-25.profile.json", "bank"),
            (RECTANGLE, EXAMPLES / "mc-forward.profile.json", "platform"),
            (EVIDENCE / "circuit-25.mission.json", EVIDENCE / "fw-25.profile.json", "footprint"),
            (EXAMPLES / "stopped-out-and-back.mission.json", PROFILE, "waypoint.stop"),
        ):
            with self.subTest(message=message):
                self.reject(["--mission", mission, "--profile", profile], message)

    def test_site_datum_and_malformed_json(self):
        payload = json.loads(RECTANGLE.read_text())
        mission = self.directory / "mission.json"
        options = ["--mission", mission, "--profile", PROFILE]
        payload["frame"]["registration"] = "another-site"
        mission.write_text(json.dumps(payload))
        self.reject(options, "environment registration")
        payload["frame"] = {"registration": "earth-aerial", "altitude": "home_relative_up"}
        mission.write_text(json.dumps(payload))
        self.reject(options, "home-relative")
        mission.write_text("{")
        self.reject(options, "invalid_json")

    def test_unsupported_policies(self):
        profile = self.directory / "profile.json"
        for field, value in (("entry", "acquire_first_waypoint"), ("terminal", "hold"),
                             ("cancel", "brake_to_hold")):
            with self.subTest(field=field):
                payload = json.loads(PROFILE.read_text())
                payload[field] = value
                profile.write_text(json.dumps(payload))
                self.reject(["--mission", RECTANGLE, "--profile", profile], f"$.{field}")


class BoundaryTests(TemporaryCase):
    def setUp(self):
        super().setUp()
        mission = self.directory / "line.json"
        mission.write_text(json.dumps({
            "schema_version": 1, "id": "short",
            "frame": {"registration": "earth-aerial", "altitude": "world_up"},
            "items": [{"type": "line", "id": "entry", "from": [0, 0, 60], "to": [0, 4, 60.2]}],
        }))
        self.run_spec = load_run(mission, PROFILE, WORLD, Config())
        self.cancel = self.directory / "cancel"
        self.supervisor = Mock()
        self.supervisor.getBasicTimeStep.return_value = 8
        self.supervisor.step.return_value = 0

    def execute(self):
        def pose(_robot, _node, _translation, _rotation, snapshot, _command, tick):
            return {"tick": tick, "webots_time_s": tick * 0.008,
                    "time_error_s": abs(snapshot.state.time_s - tick * 0.008),
                    "position_error_m": 0, "field_error_m": 0, "orientation_error_rad": 0}

        log = io.StringIO()
        with patch.object(adapter, "_pose_row", side_effect=pose):
            terminal = adapter._execute_mission(
                self.supervisor, self.run_spec, log, self.cancel, set(), None, False)
        rows = [json.loads(line) for line in log.getvalue().splitlines()]
        self.assertEqual([row["tick"] for row in rows], list(range(len(rows))))
        self.assertEqual(terminal["last_valid_tick"], len(rows) - 1)
        self.assertEqual(self.supervisor.step.call_count, len(rows) - 1)
        return terminal, rows

    def test_tangent_and_completion(self):
        state = self.run_spec.initial.tracking.snapshot.state
        self.assertEqual(state.position, (0, 0, 60))
        self.assertAlmostEqual(state.air_course, pi / 2)
        self.assertGreater(state.flight_path_angle, 0)
        final, rows = self.execute()
        self.assertEqual(final["status"], "complete")
        self.assertGreater(final["last_valid_state"]["airspeed"], 0)
        events = [event for row in rows for event in row["guidance"]["events"]]
        self.assertEqual(events.count("mission_completed"), 1)
        self.assertIsNone(rows[-1]["guidance"]["next_command"])

    def test_cancel_on_boundary(self):
        self.supervisor.step.side_effect = lambda _ms: self.cancel.touch() or 0
        final, _ = self.execute()
        self.assertEqual((final["status"], final["last_valid_tick"]), ("cancelled", 1))

    def test_model_failure_keeps_previous_boundary(self):
        original = adapter.step

        def fail_after_one(config, state, command):
            if state.time_s:
                raise ValueError("invalid model state")
            return original(config, state, command)

        with patch.object(adapter, "step", side_effect=fail_after_one):
            final, _ = self.execute()
        self.assertEqual((final["status"], final["last_valid_tick"]), ("failed", 1))
        self.assertIn("invalid model state", final["cause"])

    def test_guidance_exception_keeps_verified_boundary(self):
        with patch.object(adapter, "update", side_effect=RuntimeError("guidance failure")):
            final, rows = self.execute()
        self.assertEqual((final["status"], final["last_valid_tick"]), ("failed", 1))
        self.assertIn("guidance failure", final["cause"])
        self.assertIsNone(rows[-1]["guidance"])
