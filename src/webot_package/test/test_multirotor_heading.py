"""Native tangent heading, capability and lifecycle checks."""

from math import atan2, degrees, pi, radians
from pathlib import Path
import unittest

from webot_package.mission_contract import load_mission, load_profile
from webot_package.multirotor_guidance import Guidance, Observation, heading_command, prepare, wrap

DOCS = Path(__file__).resolve().parents[3] / "docs"
DT = 0.008


class TangentHeadingTests(unittest.TestCase):
    def make(self, direction, feedforward=False):
        mission = load_mission(DOCS / f"vslam-mission-a4a/{direction}30.mission.json")
        profile = load_profile(DOCS / "vslam-mission-a5/tangent-5.profile.json")
        path = prepare(mission, profile, tilt_limit=radians(25), accel_limit=4.5, gravity=9.81,
                       experimental_speed=True, experimental_headroom=True, tangent_heading=True)
        return Guidance(path, profile, DT, tangent_yaw_feedforward=feedforward)

    def test_tangent_profile_rejected_without_velocity_capability(self):
        mission = load_mission(DOCS / "vslam-mission-a4a/right30.mission.json")
        profile = load_profile(DOCS / "vslam-mission-a5/tangent-5.profile.json")
        with self.assertRaisesRegex(ValueError, "heading"):
            prepare(mission, profile, tilt_limit=radians(25), accel_limit=4.5, gravity=9.81,
                    experimental_speed=True, experimental_headroom=True)

    def test_entry_alignment(self):
        guide = self.make("right")
        self.assertAlmostEqual(abs(guide.heading), pi)
        obs = Observation(DT, guide.entry.position, (0, 0, 0), (0, 0, -pi/2), 0)
        self.assertAlmostEqual(guide.tick(obs)[2], -0.6)
        self.assertEqual(guide.heading_diagnostics["feedforward"], 0)

    def test_wrap_and_limit(self):
        error, feedback, raw, limited = heading_command(radians(-179), radians(179))
        self.assertAlmostEqual(degrees(error), 2)
        self.assertAlmostEqual(feedback, limited)
        self.assertAlmostEqual(raw, limited)
        self.assertEqual(heading_command(pi/2, 0, .2)[-1], .6)

    def test_discrete_feedforward_matches_reference_and_turn_sign(self):
        for direction, sign in (("left", 1), ("right", -1)):
            guide = self.make(direction, True)
            guide.phase = "tracking"
            initial = guide.heading
            sample = guide.path.evaluate(.04)
            v = tuple(5*t for t in sample.tangent)
            guide.tick(Observation(DT, sample.position, (*v, 0), (0, 0, initial), 0))
            diagnostic = guide.heading_diagnostics
            self.assertAlmostEqual(diagnostic["feedforward"], wrap(guide.heading-initial)/DT)
            self.assertAlmostEqual(diagnostic["feedforward"], sign*5/30)
            self.assertEqual(sign, 1 if diagnostic["curvature"] > 0 else -1)

    def test_cancel_freezes_last_tangent_at_low_speed(self):
        guide = self.make("left", True)
        guide.phase = "tracking"
        sample = guide.path.evaluate(.04)
        guide.tick(Observation(DT, sample.position, (*[5*t for t in sample.tangent], 0), (0, 0, 0), 0))
        heading = guide.heading
        response = guide.tick(Observation(2*DT, sample.position, (0, 0, 0), (0, 0, heading), 0),
                              cancel=True)
        self.assertEqual(guide.heading, heading)
        self.assertEqual(response[2], 0)
        self.assertEqual(guide.heading_diagnostics["feedforward"], 0)
        self.assertEqual(guide.status, "cancelled")
        with self.assertRaisesRegex(ValueError, "repeated"):
            guide.tick(Observation(2*DT, sample.position, (0, 0, 0), (0, 0, heading), 0))

    def test_heading_relative_velocity_convention(self):
        from webot_package.webot_robot_driver import enu_accel_to_body
        forward, left = enu_accel_to_body(0, 5, pi/2)
        self.assertAlmostEqual(forward, 5)
        self.assertAlmostEqual(left, 0)
        self.assertAlmostEqual(atan2(*reversed(enu_accel_to_body(-1, 5, pi/2))), atan2(1, 5))
