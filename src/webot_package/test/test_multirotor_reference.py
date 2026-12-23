"""Native unified schedule and terminal regression tests."""

from dataclasses import FrozenInstanceError
from math import dist, hypot, pi
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from webot_package.mission_contract import load_mission, load_profile
from webot_package.mission_geometry import compile_mission
from webot_package.multirotor_guidance import Observation
from webot_package.multirotor_reference import ContinuousReference, Schedule, differentiate

ROOT = Path(__file__).resolve().parents[3]
FIXTURES = ROOT / "docs/fixtures/vslam-mission-a4a"
DT = 0.008


def geometry(name):
    return compile_mission(load_mission(FIXTURES / f"{name}.mission.json")).paths[0]


class ScheduleTests(unittest.TestCase):
    def test_analytic_position_velocity_and_acceleration(self):
        for name in ("east", "left30", "right30"):
            path = geometry(name)
            law = Schedule(path, 3)
            for t in (2, 10, law.duration - 2):
                step = 0.0001
                samples = [law.sample(t + shift) for shift in (-step, 0, step)]
                refs = [path.evaluate(sample[0]) for sample in samples]
                vectors = [differentiate(ref, *sample[1:3]) for ref, sample in zip(refs, samples)]
                for (left, right), expected in (
                    ((refs[0].position, refs[2].position), vectors[1][0]),
                    ((vectors[0][0], vectors[2][0]), vectors[1][1]),
                ):
                    estimate = tuple((b-a)/(2*step) for a, b in zip(left, right))
                    self.assertLess(dist(estimate, expected), 1e-6)

    def test_feedforward_sign_and_magnitude(self):
        for name, sign in (("left30", 1), ("right30", -1)):
            ref = geometry(name).evaluate(5)
            v, accel = differentiate(ref, 4, 0)
            self.assertAlmostEqual(hypot(*accel), 16/30)
            self.assertAlmostEqual(v[0]*accel[1] - v[1]*accel[0], sign*4*16/30)
            self.assertEqual(accel[2], 0)

    def test_ramp_cruise_and_terminal(self):
        law = Schedule(geometry("east"), 4)
        self.assertEqual(law.sample(0), (0, 0, 0, "accelerate"))
        self.assertEqual(law.sample(law.ramp_time)[1:], (4, 0, "tracking"))
        self.assertEqual(law.sample(law.duration), (120, 0, 0, "terminal_hold"))
        with self.assertRaises(ValueError):
            Schedule(geometry("east"), 100)

    def test_tangent_join_has_exact_curvature_step(self):
        mission = load_mission(ROOT / "docs/contracts/examples/earth-rectangle.mission.json")
        path = compile_mission(mission).paths[0]
        join = path.sections[0].offsets[1]
        left = path.evaluate(join - 1e-6)
        right = path.evaluate(join + 1e-6)
        lv, la = differentiate(left, 4, 0)
        rv, ra = differentiate(right, 4, 0)
        self.assertLess(dist(lv, rv), 1e-6)
        self.assertAlmostEqual(dist(la, ra), 16/65)


class LifecycleTests(unittest.TestCase):
    def setUp(self):
        self.source = ContinuousReference(geometry("left30"),
                                          load_profile(FIXTURES / "mc-3.profile.json"), DT)

    def obs(self, time, position=None, velocity=(0, 0, 0)):
        return Observation(time, position or self.source.entry.position, velocity, (0, 0, pi/6), 0)

    def test_hold_reference_is_immutable_and_stamped(self):
        ref = self.source.tick(self.obs(DT))
        self.assertEqual((ref.phase, ref.sequence, ref.time), ("initial_hold", 1, DT))
        self.assertEqual(ref.velocity, (0, 0, 0))
        with self.assertRaises(FrozenInstanceError):
            ref.time = 0

    def test_reference_clock_cannot_finish_unflown_orbit(self):
        source = self.source
        source.start = source.schedule_start = 0
        source.phase = "tracking"
        time = source.schedule.duration + 1
        source.tick(self.obs(time))
        source.tick(self.obs(time + DT))
        self.assertEqual(source.laps, 0)
        self.assertFalse(source.done)

    def test_cancel_uses_measured_state_and_bounded_braking(self):
        start = self.source.tick(self.obs(DT, velocity=(3, 0, 0)), cancel=True)
        self.assertEqual(start.velocity, (3, 0, 0))
        self.assertEqual(start.acceleration, (0, 0, 0))
        later = self.source.tick(self.obs(2*DT))
        self.assertLess(later.velocity[0], 3)
        self.assertLess(abs(later.acceleration[0]), 0.85)
        self.assertEqual(self.source.status, "cancelled")

    def test_stale_boundary_enters_failed_hold(self):
        self.source.tick(self.obs(DT))
        ref = self.source.tick(self.obs(DT))
        self.assertEqual(ref.phase, "abort_braking")
        self.assertEqual(self.source.status, "failed")
        self.assertIn("stale", self.source.cause)

    def test_unified_native_selection_skips_ros_and_rest_to_rest_dispatch(self):
        from webot_package import webot_robot_driver as driver

        robot = Mock()
        robot.getBasicTimeStep.return_value = 8
        mavic = driver.MavicDriver()
        with patch.object(driver, "rclpy") as ros, patch.object(driver, "Logger"), \
                patch.object(driver, "K_VERTICAL_THRUST", 0):
            mavic.init(SimpleNamespace(robot=robot), {}, tick_reference=Mock(), native_unified=True)
        ros.init.assert_not_called()
        ros.create_node.assert_not_called()
        self.assertTrue(mavic._native_unified)
        self.assertFalse(mavic._unified_mode)
        self.assertIsNone(mavic._traj)


if __name__ == "__main__":
    unittest.main()
