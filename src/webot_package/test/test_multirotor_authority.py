"""Native authority validation, propagation and default compatibility."""

from math import cos, hypot, radians, sqrt, tan
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from webot_package.mission_contract import load_mission, load_profile
from webot_package.multirotor_authority import HorizontalAuthority
from webot_package.multirotor_guidance import prepare
from webot_package.unified_position_control import unified_step

ROOT = Path(__file__).resolve().parents[3]
FIXTURES = ROOT / "docs/fixtures/vslam-mission-a4c"


class AuthorityTests(unittest.TestCase):
    def test_default_and_independent_limits(self):
        self.assertEqual(HorizontalAuthority().tilt_rad, radians(12))
        self.assertAlmostEqual(HorizontalAuthority().effective(9.81), 9.81*tan(radians(12)))
        self.assertAlmostEqual(HorizontalAuthority(20, 2.5).effective(9.81), 2.5)
        self.assertAlmostEqual(HorizontalAuthority(12, 5.5).effective(9.81), 9.81*tan(radians(12)))
        self.assertEqual(HorizontalAuthority(30, 5.5).effective(9.81), 5.5)

    def test_invalid_limits(self):
        for tilt, accel in ((31, 2.5), (12, 5.6), (float("nan"), 2.5),
                            (12, float("inf")), (0, 2.5), (12, -1)):
            with self.subTest(tilt=tilt, accel=accel), self.assertRaises(ValueError):
                HorizontalAuthority(tilt, accel)

    def test_profile_envelope_is_separate_from_authority(self):
        mission = load_mission(FIXTURES / "north-authority.mission.json")
        profile = load_profile(FIXTURES / "mc-5.profile.json")
        authority = HorizontalAuthority(30, 5.5)
        options = {"accel_limit": authority.accel_mps2, "tilt_limit": authority.tilt_rad, "gravity": 9.81}
        with self.assertRaisesRegex(ValueError, "cruise range"):
            prepare(mission, profile, **options)
        self.assertEqual(prepare(mission, profile, experimental_speed=True, **options).length, 210)

    def test_unified_acceleration_override_preserves_default(self):
        zero = (0, 0, 0)
        args = (zero, zero, zero, 0, 0)
        baseline = unified_step(*args, v_d=(5, 0, 0))
        self.assertEqual(baseline, unified_step(*args, v_d=(5, 0, 0), a_max_xy=2.5))
        elevated = unified_step(*args, v_d=(5, 0, 0), a_max_xy=5.5)
        self.assertEqual(elevated[0], baseline[0])
        self.assertEqual(hypot(*elevated[1][:2]), 5.5)

    def test_loaded_native_limits_also_constrain_attitude_conversion(self):
        from webot_package.webot_robot_driver import accel_to_attitude

        for authority in (HorizontalAuthority(15, 2.5), HorizontalAuthority(30, 5.5)):
            roll, pitch = accel_to_attitude(10, 0, 0, tilt_max=authority.tilt_rad,
                                            accel_max=authority.accel_mps2)
            self.assertAlmostEqual(roll, 0)
            self.assertAlmostEqual(9.81*tan(pitch), authority.effective(9.81))

    def test_collective_compensation_limits_and_combined_tilt(self):
        from webot_package.webot_robot_driver import collective_tilt_compensation

        limit = HorizontalAuthority(25, 4.5).tilt_rad
        for tilt in (0, 10, 12, 19.5, 25, 28):
            angle = radians(tilt)
            with self.subTest(tilt=tilt):
                baseline = collective_tilt_compensation(angle, 0)
                experimental = collective_tilt_compensation(angle, 0, tilt_max=limit)
                self.assertAlmostEqual(baseline, 1 / sqrt(cos(radians(min(12, tilt)))))
                self.assertAlmostEqual(experimental, 1 / sqrt(cos(radians(min(25, tilt)))))
                if tilt <= 12:
                    self.assertEqual(baseline, experimental)
        roll, pitch = radians(11), radians(17)
        self.assertAlmostEqual(collective_tilt_compensation(roll, pitch, limit),
                               1 / sqrt(cos(roll) * cos(pitch)))
        self.assertAlmostEqual(collective_tilt_compensation(limit - 1e-10, 0, limit),
                               collective_tilt_compensation(limit + 1e-10, 0, limit))

    def test_native_collective_call_and_diagnostics_share_resolved_bound(self):
        from geometry_msgs.msg import Twist
        from webot_package import webot_robot_driver as driver

        for authority in (None, HorizontalAuthority(), HorizontalAuthority(20, 3.5),
                          HorizontalAuthority(25, 4.5)):
            with self.subTest(authority=authority):
                robot = Mock()
                robot.getBasicTimeStep.return_value = 8
                robot.getTime.return_value = 0.008
                devices = {name: Mock() for name in ("inertial unit", "gps", "gyro")}
                devices["inertial unit"].getRollPitchYaw.return_value = radians(11), radians(17), 0
                devices["gps"].getValues.return_value = 0, 0, 45
                devices["gps"].getSpeedVector.return_value = 0, 0, 0
                devices["gyro"].getValues.return_value = 0, 0, 0
                robot.getDevice.side_effect = lambda name: devices.setdefault(name, Mock())
                mavic, sink = driver.MavicDriver(), Mock()
                with patch.object(driver, "Logger"), patch.object(driver, "K_VERTICAL_THRUST", 0):
                    mavic.init(SimpleNamespace(robot=robot), {}, tick_reference=Mock(return_value=Twist()),
                               horizontal_authority=authority, altitude_sink=sink)
                    mavic.step()
                values = sink.call_args.kwargs
                bound = authority.tilt_rad if authority else radians(12)
                self.assertEqual(values["compensation_limit_rad"], bound)
                expected = 1 / sqrt(max(cos(radians(11)) * cos(radians(17)), cos(bound)))
                self.assertAlmostEqual(values["tilt_compensation"], expected)
                self.assertAlmostEqual(values["collective_target"], values["uncompensated_collective"] * expected)

    def test_authority_requires_native_ownership(self):
        from webot_package import webot_robot_driver as driver

        robot = Mock()
        robot.getBasicTimeStep.return_value = 8
        mavic = driver.MavicDriver()
        with patch.object(driver, "rclpy") as ros, self.assertRaisesRegex(ValueError, "native"):
            mavic.init(SimpleNamespace(robot=robot), {}, horizontal_authority=HorizontalAuthority(20, 3.5))
        ros.init.assert_not_called()

    def test_launcher_records_both_authority_parameters_in_child_spec_and_log(self):
        import json
        from webot_package import multirotor_webots as launcher

        with TemporaryDirectory() as directory:
            log = Path(directory) / "flight.jsonl"
            args = ["launcher", "--mission", str(FIXTURES / "north-authority.mission.json"),
                    "--profile", str(FIXTURES / "mc-5.profile.json"), "--log", str(log),
                    "--experimental-speed", "--max-tilt-deg", "20", "--max-horizontal-accel", "3.5"]

            def check(_command, *, env, start_new_session):
                spec = json.loads((Path(env["MC_A4A_DIR"]) / "spec.json").read_text())
                self.assertEqual(spec["horizontal_authority"], {"tilt_deg": 20, "accel_mps2": 3.5})
                self.assertTrue(start_new_session)
                self.assertEqual(spec["executor"], "velocity")
                return SimpleNamespace(returncode=1)

            with patch("sys.argv", args), patch.object(launcher.subprocess, "run", side_effect=check):
                launcher.main()
            metadata = json.loads(log.read_text().splitlines()[0])
            self.assertTrue(metadata["experimental_speed"])
            self.assertEqual(metadata["effective_horizontal_accel"], 3.5)
