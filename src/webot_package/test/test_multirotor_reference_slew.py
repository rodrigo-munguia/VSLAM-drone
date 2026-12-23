"""Native velocity-reference slew and guard behavior."""

import json
from math import cos, dist, radians, sin
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from webot_package.mission_contract import load_mission, load_profile
from webot_package.multirotor_guidance import Guidance, Observation, prepare, validate_reference_slew

ROOT = Path(__file__).resolve().parents[3]
ROUTE = ROOT / "docs/fixtures/vslam-mission-a4a/right30.mission.json"
PROFILE = ROOT / "docs/fixtures/vslam-mission-a4d/h3.profile.json"
DT = 0.008


class ReferenceSlewTests(unittest.TestCase):
    def setUp(self):
        self.profile = load_profile(PROFILE)
        self.path = prepare(load_mission(ROUTE), self.profile, tilt_limit=radians(25),
                            accel_limit=4.5, gravity=9.81, experimental_speed=True,
                            experimental_headroom=True)

    def make(self, limit=None):
        guidance = Guidance(self.path, self.profile, DT, experimental_headroom=True, reference_slew=limit)
        guidance.phase = "tracking"
        return guidance

    def observe(self, time=DT, position=None, speed=5):
        reference = self.path.evaluate(0)
        return Observation(time, position or reference.position,
                           (*[speed*t for t in reference.tangent], 0), (0, 0, 0), 0)

    def test_default_and_finite_range(self):
        self.assertEqual(self.make().reference_slew, 0.85)
        self.assertEqual(self.make(2).reference_slew, 2)
        for invalid in (0, -0.2, 2.01, float("nan"), float("inf")):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                validate_reference_slew(invalid)

    def test_constant_magnitude_turn_uses_vector_slew(self):
        probe = self.make(2)
        probe.speed_trim = 1.4
        probe.tick(self.observe())
        target = probe.reference_diagnostics["limited_enu"]
        for limit in (0.85, 1.25, 2):
            guide = self.make(limit)
            guide.speed_trim = 1.4
            angle = 0.02
            guide.command = (cos(angle)*target[0] - sin(angle)*target[1],
                             sin(angle)*target[0] + cos(angle)*target[1])
            before = guide.command
            after, *_ = guide.tick(self.observe())
            self.assertAlmostEqual(dist(after, before), limit*DT)
            self.assertLess(dist(after, target), dist(before, target))

    def test_same_override_applies_to_braking_and_resets_trim(self):
        guide = self.make(1.5)
        guide.speed_trim = 1.4
        guide.command = (5, 0)
        after, *_ = guide.tick(self.observe(), cancel=True)
        self.assertAlmostEqual(after[0], 5 - 1.5*DT)
        self.assertEqual(guide.phase, "braking")
        self.assertEqual(guide.speed_trim, 0)

    def test_overspeed_and_corridor_guards_remain_active(self):
        guide = self.make(1.5)
        for tick in range(1, 33):
            guide.tick(self.observe(time=tick*DT, speed=5.8))
        self.assertEqual(guide.cause, "experimental ground-speed guard")
        guide = self.make(1.5)
        guide.tick(self.observe(position=(0, -16, 45)))
        self.assertEqual(guide.cause, "tracking corridor exceeded")
        self.assertEqual(guide.phase, "braking")

    def test_cli_metadata_and_unified_rejection(self):
        from webot_package import multirotor_webots as launcher

        with TemporaryDirectory() as directory:
            log = Path(directory) / "test.jsonl"
            args = ["launcher", "--mission", str(ROUTE), "--profile", str(PROFILE), "--log", str(log),
                    "--experimental-speed", "--experimental-headroom", "--max-reference-slew-mps2", "1.5"]
            with patch("sys.argv", [*args, "--executor", "unified"]):
                with self.assertRaises(SystemExit) as result:
                    launcher.main()
                self.assertEqual(result.exception.code, 2)
                self.assertFalse(log.exists())

            def read_spec(_command, *, env, start_new_session):
                spec = json.loads((Path(env["MC_A4A_DIR"]) / "spec.json").read_text())
                self.assertEqual(spec["reference_slew_mps2"], 1.5)
                return SimpleNamespace(returncode=1)

            with patch("sys.argv", args), patch.object(launcher.subprocess, "run", side_effect=read_spec):
                launcher.main()
            self.assertEqual(json.loads(log.read_text().splitlines()[0])["reference_slew_mps2"], 1.5)
