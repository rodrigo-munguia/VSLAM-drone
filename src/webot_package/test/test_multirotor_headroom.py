"""Experimental reference range, trim and actual-speed safety tests."""

from dataclasses import replace
from math import hypot, radians
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from webot_package.mission_contract import load_mission, load_profile
from webot_package.multirotor_guidance import Guidance, Observation, prepare

ROOT = Path(__file__).resolve().parents[3]
PROFILES = ROOT / "docs/fixtures/vslam-mission-a4d"
NORTH = ROOT / "docs/fixtures/vslam-mission-a4c/north-authority.mission.json"
DT = 0.008


class HeadroomTests(unittest.TestCase):
    def setUp(self):
        self.mission = load_mission(NORTH)
        self.profile = load_profile(PROFILES / "h2.profile.json")
        self.options = dict(accel_limit=4.5, tilt_limit=radians(25), gravity=9.81)

    def guidance(self, profile=None):
        profile = profile or self.profile
        path = prepare(self.mission, profile, **self.options, experimental_speed=True,
                       experimental_headroom=True)
        guidance = Guidance(path, profile, DT, experimental_headroom=True)
        guidance.phase = "tracking"
        return guidance

    def test_opt_in_range_and_target_are_independent(self):
        for experimental_speed in (False, True):
            with self.assertRaises(ValueError):
                prepare(self.mission, self.profile, **self.options, experimental_speed=experimental_speed)
        with self.assertRaisesRegex(ValueError, "requires experimental speed"):
            prepare(self.mission, self.profile, **self.options, experimental_headroom=True)
        path = prepare(self.mission, self.profile, **self.options, experimental_speed=True,
                       experimental_headroom=True)
        self.assertEqual(path.length, 210)
        for target, ceiling in ((5, 7.001), (5.001, 6.5)):
            invalid = replace(self.profile, speed=replace(self.profile.speed, target_mps=target, max_mps=ceiling))
            with self.assertRaisesRegex(ValueError, "cruise range"):
                prepare(self.mission, invalid, **self.options, experimental_speed=True,
                        experimental_headroom=True)

    def test_vector_clamp_and_expanded_trim(self):
        guide = self.guidance()
        guide.speed_trim = 1.499
        position = (guide.entry.position[0] + 3, *guide.entry.position[1:])
        guide.tick(Observation(DT, position, (0, 4, 0), (0, 0, 0), 0))
        reference = guide.reference_diagnostics
        self.assertEqual(guide.speed_trim, 1.5)
        self.assertEqual(reference["tangential_target"], 5)
        self.assertGreater(abs(reference["cross_track_correction"]), 0)
        self.assertGreater(hypot(*reference["pre_limit_enu"]), 6.5)
        self.assertAlmostEqual(hypot(*reference["limited_enu"]), 6.5)
        self.assertTrue(reference["trim_clamped"])
        self.assertTrue(reference["vector_clipped"])

    def test_speed_guard_uses_measurement_and_persistence(self):
        guide = self.guidance()
        position = guide.entry.position
        for tick in range(1, 62):
            velocity = (0, 5.8 if tick != 24 else 5.6, 0)
            guide.tick(Observation(tick*DT, position, velocity, (0, 0, 0), 0))
            if tick < 55:
                self.assertIsNone(guide.status)
        self.assertEqual(guide.status, "failed")
        self.assertEqual(guide.cause, "experimental ground-speed guard")
        self.assertEqual(guide.speed_trim, 0)
        self.assertEqual(guide.reference_diagnostics["limited_enu"], (0, 0))

    def test_cancellation_clears_trim_before_slew_to_hold(self):
        guide = self.guidance()
        guide.speed_trim = 1.4
        guide.command = (0, 6.4)
        output, *_ = guide.tick(Observation(DT, guide.entry.position, (0, 5, 0),
                                            (0, 0, 0), 0), cancel=True)
        self.assertAlmostEqual(output[1], 6.4 - 0.85*DT)
        self.assertEqual(guide.reference_diagnostics["trim"], 0)
        self.assertEqual(guide.reference_diagnostics["limited_enu"], (0, 0))
        self.assertEqual(guide.status, "cancelled")

    def test_default_guide_has_no_new_guard(self):
        guide = self.guidance()
        default = Guidance(guide.path, guide.profile, DT)
        self.assertIsNone(default.speed_guard)

    def test_cli_rejects_unified_and_records_headroom_metadata(self):
        from webot_package import multirotor_webots

        with TemporaryDirectory() as directory:
            path = Path(directory) / "run.jsonl"
            args = ["launcher", "--mission", str(NORTH), "--profile", str(PROFILES / "h2.profile.json"),
                    "--log", str(path), "--experimental-speed", "--experimental-headroom"]
            with patch("sys.argv", [*args, "--executor", "unified"]):
                with self.assertRaises(SystemExit) as result:
                    multirotor_webots.main()
                self.assertEqual(result.exception.code, 2)
                self.assertFalse(path.exists())
            with patch("sys.argv", args), patch.object(multirotor_webots.subprocess, "run",
                                                       return_value=SimpleNamespace(returncode=1)):
                multirotor_webots.main()
            meta = json.loads(path.read_text().splitlines()[0])
            self.assertEqual(meta["profile"]["speed"]["target_mps"], 5)
            self.assertEqual(meta["reference_ceiling_mps"], 6.5)
            self.assertEqual(meta["ground_speed_guard_mps"], 5.7)
            self.assertEqual(meta["ground_speed_guard_duration_s"], 0.24)
