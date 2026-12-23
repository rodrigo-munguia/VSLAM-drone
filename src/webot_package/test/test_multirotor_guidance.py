"""Focused A4a guidance and native tick-source tests."""

from io import StringIO
import json
from math import cos, pi, sin
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from webot_package.mission_contract import load_mission, load_profile
from webot_package.multirotor_guidance import Guidance, Observation, prepare


ROOT = Path(__file__).resolve().parents[3]
FIXTURES = ROOT / "docs/fixtures/vslam-mission-a4a"
EXAMPLES = ROOT / "docs/contracts/examples"
DT = 0.008


def plan(name="left30", profile="mc-3", profile_directory=FIXTURES):
    mission = load_mission(FIXTURES / f"{name}.mission.json")
    profile = load_profile(profile_directory / f"{profile}.profile.json")
    path = prepare(mission, profile, accel_limit=2.5, tilt_limit=pi / 15, gravity=9.81)
    return Guidance(path, profile, DT)


class GuidanceTests(unittest.TestCase):
    def test_directed_orbit_progress_seam_and_completion(self):
        guidance = plan()
        guidance.phase = "tracking"
        events = []
        increments = 0.024
        for tick in range(1, int(guidance.path.length / increments) + 3):
            progress = tick * increments
            ref = guidance.path.evaluate(progress, wrap=True)
            v = tuple(3 * component for component in ref.tangent)
            guidance.tick(Observation(tick * DT, ref.position, (*v, 0),
                                      (0, 0, guidance.heading), 0))
            events.extend(guidance.events)
            if guidance.status:
                break
        self.assertEqual(events.count("lap_completed"), 1)
        self.assertEqual(events.count("mission_completed"), 1)
        self.assertEqual(guidance.progress, guidance.path.length)

    def test_projection_cannot_jump_to_distinct_orbit_branch(self):
        guidance = plan()
        guidance.phase = "tracking"
        ref = guidance.path.evaluate(guidance.path.length / 2)
        guidance.tick(Observation(DT, ref.position, (0, 0, 0), (0, 0, 0), 0))
        self.assertEqual(guidance.progress, 0)
        self.assertEqual(guidance.status, "failed")

    def test_cancel_slews_then_holds(self):
        guidance = plan()
        guidance.phase = "tracking"
        ref = guidance.entry
        guidance.command = (0.5, 0)
        first, *_ = guidance.tick(Observation(DT, ref.position, (0, 0, 0),
                                              (0, 0, guidance.heading), 0), cancel=True)
        self.assertAlmostEqual(first[0], 0.5 - 0.85 * DT)
        for tick in range(2, 260):
            command, *_ = guidance.tick(Observation(tick * DT, ref.position, (0, 0, 0),
                                                    (0, 0, guidance.heading), 0))
        self.assertEqual(guidance.status, "cancelled")
        self.assertEqual(guidance.phase, "hold")
        self.assertEqual(command, (0, 0))

    def test_preflight_rejects_wrong_profile_and_insufficient_turn_authority(self):
        with self.assertRaisesRegex(ValueError, "platform"):
            plan(profile="fw-forward", profile_directory=EXAMPLES)
        mission = load_mission(FIXTURES / "left30.mission.json")
        profile = load_profile(FIXTURES / "mc-3.profile.json")
        with self.assertRaisesRegex(ValueError, "turn requires"):
            prepare(mission, profile, accel_limit=0.1, tilt_limit=pi / 15, gravity=9.81)

    def test_stale_state_is_rejected(self):
        guidance = plan()
        observation = Observation(DT, guidance.entry.position, (0, 0, 0), (0, 0, 0), 0)
        guidance.tick(observation)
        with self.assertRaisesRegex(ValueError, "repeated"):
            guidance.tick(observation)

    def test_absolute_heading_shortest_correction(self):
        guidance = plan()
        p = guidance.entry.position
        _, _, positive, *_ = guidance.tick(Observation(DT, p, (0, 0, 0), (0, 0, 0), 0))
        _, _, negative, *_ = guidance.tick(Observation(2 * DT, p, (0, 0, 0), (0, 0, pi / 2), 0))
        self.assertGreater(positive, 0)
        self.assertLess(negative, 0)
        self.assertLessEqual(abs(negative), 0.6)


class NativeOwnershipTests(unittest.TestCase):
    def setUp(self):
        from webot_package import multirotor_webots
        self.adapter = multirotor_webots

    def test_native_mode_has_no_ros_command_ingress(self):
        from webot_package import webot_robot_driver
        driver = self.adapter.MavicDriver()
        robot = Mock()
        robot.getBasicTimeStep.return_value = 8
        with patch.object(webot_robot_driver, "rclpy") as ros, \
                patch.object(webot_robot_driver, "Logger"), \
                patch.object(webot_robot_driver, "K_VERTICAL_THRUST", 0.0):
            driver.init(SimpleNamespace(robot=robot), {}, tick_reference=Mock())
        ros.init.assert_not_called()
        ros.create_node.assert_not_called()

    def test_altitude_diagnostics_are_additive_and_clear_on_stale_tick(self):
        with TemporaryDirectory() as directory:
            rows = []
            for enabled in (False, True):
                law = plan()
                log = StringIO()
                runner = self.adapter.TickReference(Path(directory), law, log, None,
                                                    altitude_diagnostics=enabled)
                x, y, z = law.entry.position
                state = ((x, y, z - 3), (0, 0, 0), (0, 0, law.heading), 0)
                command = runner(DT, *state)
                runner.record_altitude(command_mps=command.linear.z)
                runner(DT, *state)
                runner.record_altitude(command_mps=0.0)
                rows.append([json.loads(line) for line in log.getvalue().splitlines()])
            diagnostic = rows[1].pop(1)
            self.assertEqual(rows[0], rows[1])
            self.assertEqual(diagnostic["record"], "altitude")
            self.assertEqual(diagnostic["tick"], 1)
            self.assertAlmostEqual(diagnostic["raw_command_mps"], 2.4)
            self.assertEqual(diagnostic["limited_command_mps"], 1.6)
            self.assertEqual(diagnostic["driver"]["command_mps"], 1.6)

    def test_native_conversion_and_fault_zeroes_previous_reference(self):
        guidance = plan()
        guidance.phase = "tracking"
        with TemporaryDirectory() as directory:
            log = StringIO()
            reference = self.adapter.TickReference(Path(directory), guidance, log, None)
            args = (guidance.entry.position, (3, 0, 0), (0, 0, pi / 2), 0)
            first = reference(DT, *args)
            first_row = json.loads(log.getvalue().splitlines()[0])
            east, north = first_row["command_enu"]
            self.assertAlmostEqual(first.linear.x, cos(pi / 2) * east + sin(pi / 2) * north)
            self.assertAlmostEqual(first.linear.y, -sin(pi / 2) * east + cos(pi / 2) * north)
            self.assertNotEqual(first.linear.y, 0)
            stale = reference(DT, *args)
            self.assertEqual((stale.linear.x, stale.linear.y, stale.linear.z, stale.angular.z), (0,) * 4)
            self.assertIn("repeated", reference.failure)


if __name__ == "__main__":
    unittest.main()
