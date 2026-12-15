"""Dispatch, preflight, provenance and orchestration regressions."""

from contextlib import redirect_stderr, redirect_stdout
from io import StringIO
import json
from pathlib import Path
import signal
import subprocess
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from webot_package import mission_runner

DOCS = Path(__file__).resolve().parents[3] / "docs"
EXAMPLES = DOCS / "contracts/examples"
RECTANGLE = EXAMPLES / "earth-rectangle.mission.json"
FW = EXAMPLES / "fw-forward.profile.json"
MC = DOCS / "vslam-mission-a4d/h3.profile.json"
TANGENT = DOCS / "vslam-mission-a5/tangent-5.profile.json"


class RunnerTests(unittest.TestCase):
    def setUp(self):
        workspace = TemporaryDirectory()
        self.addCleanup(workspace.cleanup)
        self.root = Path(workspace.name)
        self.log = self.root / "out/flights.jsonl"

    def args(self, profile=FW, *options, mission=RECTANGLE):
        return ["--mission", str(mission), "--profile", str(profile),
                "--log", str(self.log), *options]

    def dry(self, profile=FW, *options, mission=RECTANGLE):
        stdout = StringIO()
        with redirect_stdout(stdout), patch.object(subprocess, "Popen") as process:
            self.assertEqual(mission_runner.main(self.args(profile, "--dry-run", *options, mission=mission)), 0)
        process.assert_not_called()
        self.assertFalse(self.log.parent.exists())
        return json.loads(stdout.getvalue())

    def reject(self, message, profile=FW, *options, mission=RECTANGLE):
        stderr = StringIO()
        with redirect_stderr(stderr), patch.object(subprocess, "Popen") as process:
            try:
                code = mission_runner.main(self.args(profile, "--dry-run", *options, mission=mission))
            except SystemExit as error:
                code = error.code
        self.assertEqual(code, 2, stderr.getvalue())
        self.assertIn(message, stderr.getvalue())
        process.assert_not_called()

    def test_payload_ros_preflight_is_opt_in_on_both_platforms(self):
        for profile in (FW, MC):
            options = ("--configuration", "mc-continuous") if profile == MC else ()
            result = self.dry(profile, "--payload", "slam-rigid", "--sensors",
                              "slam-sensors-default", "--render", "--ros-payload",
                              "--ros-bag", str(self.root / "bag"),
                              "--estimator-enable-time", "12", "--evaluation-start", "22", *options)
            self.assertEqual(result["ros_payload"]["bag"], str(self.root / "bag"))
            self.assertEqual(result["ros_payload"]["calibration"]["width"], 400)
            self.assertEqual(result["lifecycle"]["planned_evaluation_start_s"], 22)
            self.assertFalse(result["lifecycle"]["estimator_executed"])
        self.assertNotIn("ros_payload", self.dry())
        self.reject("--ros-payload requires --sensors", FW, "--ros-payload")
        self.reject("--ros-bag requires --ros-payload", FW, "--ros-bag", str(self.root / "bag"))

    def test_fixed_wing_preflight_and_alternative_environment(self):
        result = self.dry(FW, "--environment", "earth_aerial_probe_20.wbt")
        self.assertEqual((result["executor"], result["configuration"]["id"]), ("fixed-wing", "fw-default"))
        self.assertEqual(result["geometry"]["closed_section_laps"], [2])
        self.assertIn("initial_state", result["resolved"])
        self.assertTrue(result["environment"].endswith("/earth_aerial_probe_20.wbt"))
        self.assertTrue(result["runtime"]["render"])
        self.assertEqual(result["runtime"]["mode"], "realtime")

    def test_velocity_profiles_share_settings_but_feedforward_is_conditional(self):
        fixed = self.dry(MC, "--configuration", "mc-continuous")
        tangent = self.dry(TANGENT, "--configuration", "mc-continuous")
        self.assertEqual(fixed["geometry"], tangent["geometry"])
        self.assertEqual(fixed["configuration"], tangent["configuration"])
        self.assertEqual(fixed["resolved"]["reference_slew_mps2"], 1.3)
        self.assertEqual(fixed["resolved"]["horizontal_authority"], {"tilt_deg": 25, "accel_mps2": 4.5})
        self.assertNotIn("--tangent-yaw-feedforward", fixed["runtime"]["invocation"])
        self.assertIn("--tangent-yaw-feedforward", tangent["runtime"]["invocation"])
        self.assertEqual(tangent["runtime"]["mode"], "fast")
        self.assertFalse(tangent["runtime"]["render"])

    def test_multirotor_defaults_and_unified_preflight(self):
        for executor, name in (("velocity", "mc-conservative"), ("unified", "mc-unified")):
            result = self.dry(EXAMPLES / "mc-fixed.profile.json", "--executor", executor)
            self.assertEqual(result["configuration"]["id"], name)
            self.assertEqual(result["resolved"]["horizontal_authority"], {"tilt_deg": 12, "accel_mps2": 2.5})
            self.assertNotIn("--experimental-speed", result["runtime"]["invocation"])
        self.reject("heading", TANGENT, "--executor", "unified")

    def test_rejects_selectors_and_conflicting_configuration(self):
        self.reject("invalid choice", FW, "--platform", "hovercraft")
        self.reject("invalid choice", FW, "--executor", "autopilot")
        self.reject("conflicts with profile", FW, "--platform", "multirotor")
        self.reject("incompatible with fixed_wing", FW, "--executor", "velocity")
        self.reject("invalid configuration identifier", FW, "--configuration", "../config")
        self.reject("unknown configuration", FW, "--configuration", "missing")
        self.reject("incompatible with fixed_wing/fixed-wing", FW, "--configuration", "mc-unified")
        self.reject("speed.max_mps=7", EXAMPLES / "mc-fixed.profile.json", "--configuration", "mc-continuous")
        self.reject("unrecognized arguments", FW, "--max-tilt-deg", "35")

    def test_rejects_invalid_bundled_configuration_values(self):
        config = mission_runner.CONFIGURATIONS / "mc-continuous.json"
        content = json.loads(config.read_text())
        content["settings"]["max_horizontal_accel"] = 6
        (self.root / config.name).write_text(json.dumps(content))
        with patch.object(mission_runner, "CONFIGURATIONS", self.root):
            self.reject("max_horizontal_accel", MC, "--configuration", "mc-continuous")

    def test_delegates_mission_semantic_and_feasibility_errors(self):
        self.reject("unsupported_capability", FW, mission=EXAMPLES / "stopped-out-and-back.mission.json")
        self.reject("bank", DOCS / "vslam-mission-a3b/fw-25.profile.json")
        profile = json.loads(FW.read_text())
        profile["speed"]["kind"] = "ground_horizontal"
        source = self.root / "profile.json"
        source.write_text(json.dumps(profile))
        self.reject("speed", source)
        mission = json.loads(RECTANGLE.read_text())
        mission["frame"]["altitude"] = "home_relative_up"
        route = self.root / "route.json"
        route.write_text(json.dumps(mission))
        self.reject("home-relative", FW, mission=route)
        mission["frame"] = {"registration": "earth-other", "altitude": "world_up"}
        route.write_text(json.dumps(mission))
        self.reject("registration", FW, mission=route)

    def test_invalid_outputs_and_environments(self):
        self.reject("only the audited", MC, "--configuration", "mc-continuous",
                    "--environment", "earth_aerial_probe_20.wbt")
        self.reject("no audited", FW, "--environment", "mars.wbt")
        self.reject("No such file", FW, mission=self.root / "missing.json")
        self.reject("cannot replace inputs", FW, "--log", str(RECTANGLE))
        self.reject("must be distinct", FW, "--manifest", str(self.log))
        self.reject("not a writable file", FW, "--log", str(self.root))
        self.reject("requires --images", FW, "--capture-at", "3")
        self.reject("requires rendering", FW, "--images", str(self.root/"images"), "--no-rendering")

    def test_terminal_status_and_callback_manifest(self):
        from webot_package import fixed_wing_webots

        for native_exit, terminal in ((0, "complete"), (1, "failed"), (130, "cancelled")):
            with self.subTest(native_exit=native_exit), patch.object(
                    fixed_wing_webots, "_run_mission_process", return_value=native_exit) as webots:
                self.assertEqual(mission_runner.main(self.args()), native_exit)
            webots.assert_called_once()
            result = json.loads(self.log.with_name(self.log.name+".manifest.json").read_text())
            self.assertEqual((result["status"], result["exit_status"]), (terminal, native_exit))
            self.assertEqual(result["inputs"]["mission"]["sha256"], result["resolved"]["mission_sha256"])

    def test_sigterm_reaches_native_handler_and_records_cancelled(self):
        prior = signal.getsignal(signal.SIGTERM)
        with patch.object(subprocess, "Popen") as popen:
            process = popen.return_value.__enter__.return_value

            def native_wait(*, timeout):
                self.assertEqual(timeout, .2)
                active = signal.getsignal(signal.SIGTERM)
                self.assertIsNot(active, prior)
                directory = Path(popen.call_args.kwargs["env"]["FW_A3B_MISSION_DIR"])
                active(signal.SIGTERM, None)
                self.assertTrue((directory / "cancel").is_file())
                (directory / "result").write_text("cancelled")
                return 130

            process.wait.side_effect = native_wait
            self.assertEqual(mission_runner.main(self.args()), 130)
        self.assertIs(signal.getsignal(signal.SIGTERM), prior)
        manifest = json.loads(self.log.with_name(self.log.name+".manifest.json").read_text())
        self.assertEqual((manifest["status"], manifest["exit_status"]), ("cancelled", 130))
