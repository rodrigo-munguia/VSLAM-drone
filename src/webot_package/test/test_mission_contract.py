"""Deterministic tests of the V1 mission authoring boundary."""

from dataclasses import FrozenInstanceError, replace
import json
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from webot_package.mission_contract import (
    Capabilities, ContractError, load_mission, load_profile, validate_semantics,
)


PACKAGE = Path(__file__).resolve().parents[1]
EXAMPLES = PACKAGE.parents[1] / "docs" / "contracts" / "examples"

# These describe intended research executors, not available flight integrations.
CONTINUOUS = frozenset(("waypoint.fly_through", "line", "arc", "orbit", "circuit",
                        "rounded_waypoints"))
FW = Capabilities(
    "fixed_wing", frozenset(("continuous_fixed_wing",)), CONTINUOUS,
    frozenset(("aircraft_managed",)), frozenset(("air_total",)),
    frozenset(("simulator",)), frozenset(("first_tangent",)),
    frozenset(("end_simulation",)), frozenset(("end_simulation",)),
)
MC = Capabilities(
    "multirotor", frozenset(("continuous_holonomic",)),
    CONTINUOUS | {"waypoint.stop", "hover"}, frozenset(("fixed", "path_tangent")),
    frozenset(("ground_horizontal",)), frozenset(("simulator",)),
    frozenset(("first_tangent", "acquire_first_waypoint")),
    frozenset(("hold", "end_simulation")), frozenset(("brake_to_hold", "end_simulation")),
)
MC_STOPPED = replace(MC, guidance={"stop_and_go"}, items={"waypoint.stop"}, entry={"acquire_first_waypoint"})


def _mission(name):
    return load_mission(EXAMPLES / f"{name}.mission.json")


def _profile(name):
    return load_profile(EXAMPLES / f"{name}.profile.json")


class MissionContractTest(unittest.TestCase):
    """Exercise normalization, strict documents and executor diagnostics."""

    def setUp(self):
        """Provide a dedicated file for mutated contract inputs."""
        temporary = TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.path = Path(temporary.name) / "value.json"

    def write(self, document):
        """Write one JSON document and return its path."""
        self.path.write_text(json.dumps(document), encoding="utf-8")
        return self.path

    def sample_mission(self, items):
        """Build a small mission for structural and semantic edge cases."""
        return {
            "schema_version": 1,
            "id": "test",
            "frame": {"registration": "earth", "altitude": "world_up"},
            "items": items,
        }

    def assert_structural(self, loader, document, code, path, item_id=None):
        """Check the precise stable loader diagnostic."""
        with self.assertRaises(ContractError) as context:
            loader(self.write(document))
        diagnostic = context.exception.diagnostic
        self.assertEqual((diagnostic.code, diagnostic.path, diagnostic.item_id),
                         (code, path, item_id))

    def test_shared_rectangle_accepted_by_all_compatible_profiles(self):
        """Reuse one equal mission object under deterministic MC and FW checks."""
        mission = _mission("earth-rectangle")
        before = hash(mission)
        for profile_name, capability in (("mc-fixed", MC), ("mc-forward", MC), ("fw-forward", FW)):
            with self.subTest(profile=profile_name):
                profile = _profile(profile_name)
                profile_hash = hash(profile)
                self.assertEqual(validate_semantics(mission, profile, capability), ())
                self.assertEqual(hash(profile), profile_hash)
                self.assertEqual(mission, _mission("earth-rectangle"))
                self.assertEqual(hash(mission), before)
        rectangle = mission.items[0]
        self.assertEqual(rectangle.parameter("laps"), 2)
        self.assertEqual(rectangle.parameter("radius_m"), 65.0)
        self.assertEqual(rectangle.parameter("vertices")[0], (-120.0, -100.0, 60.0))

    def test_circuit_and_declared_waypoint_arrivals(self):
        """Parse explicit line and arc segments and both arrival names."""
        race = _mission("earth-racetrack")
        self.assertEqual([s.type for s in race.items[0].segments], ["line", "arc", "line", "arc"])
        self.assertEqual(validate_semantics(race, _profile("fw-forward"), FW), ())
        stops = _mission("stopped-out-and-back")
        self.assertEqual(stops.frame.altitude, "home_relative_up")
        self.assertEqual(validate_semantics(stops, _profile("mc-stopped"), MC_STOPPED), ())
        through = load_mission(self.write(self.sample_mission(
            [{"id": "pass", "type": "waypoint", "enu": [10, 0, 60], "arrival": "fly_through"}]
        )))
        self.assertEqual(validate_semantics(through, _profile("fw-forward"), FW), ())

    def test_hover_stops_and_explicit_executor_subset(self):
        """Distinguish supported MC hover, incompatible FW and an executor subset."""
        orbit = _mission("orbit-and-inspect")
        self.assertEqual(validate_semantics(orbit, _profile("mc-orbit"), MC), ())
        (hover,) = validate_semantics(orbit, _profile("fw-forward"), FW)
        self.assertEqual((hover.code, hover.path, hover.item_id, hover.required_capability),
                         ("unsupported_capability", "$.items[2]", "inspect", "items:hover"))
        overclaim = replace(FW, items=FW.items | {"hover", "waypoint.stop"})
        self.assertEqual(validate_semantics(orbit, _profile("fw-forward"), overclaim), (hover,))
        errors = validate_semantics(_mission("stopped-out-and-back"), _profile("fw-forward"), overclaim)
        self.assertEqual([error.item_id for error in errors], ["start", "out", "return"])
        self.assertTrue(all(error.required_capability == "items:waypoint.stop" for error in errors))
        orbitless = replace(MC, items=MC.items - {"orbit"})
        (missing,) = validate_semantics(orbit, _profile("mc-orbit"), orbitless)
        self.assertEqual((missing.item_id, missing.required_capability), ("survey", "items:orbit"))

    def test_circuit_requires_child_capabilities(self):
        """Report the nested source path if the executor cannot evaluate arcs."""
        line_only = replace(FW, items=FW.items - {"arc"})
        diagnostics = validate_semantics(_mission("earth-racetrack"), _profile("fw-forward"), line_only)
        self.assertEqual([(d.path, d.item_id, d.required_capability) for d in diagnostics], [
            ("$.items[0].segments[1]", "east-turn", "items:arc"),
            ("$.items[0].segments[3]", "west-turn", "items:arc"),
        ])

    def test_immutable_content_and_key_order_normalization(self):
        """Freeze nested values and ignore JSON object member ordering."""
        mission = _mission("earth-rectangle")
        base = json.loads((EXAMPLES / "earth-rectangle.mission.json").read_text())
        self.path.write_text(json.dumps(base, sort_keys=True))
        self.assertEqual(mission, load_mission(self.path))
        with self.assertRaises(FrozenInstanceError):
            mission.frame.registration = "different"
        with self.assertRaises(TypeError):
            mission.items[0].parameter("vertices")[0][0] = 1
        with self.assertRaises(FrozenInstanceError):
            _profile("mc-fixed").heading.heading_deg = 5.0
        items = {"line"}
        frozen = replace(MC, items=items)
        items.add("hover")
        self.assertEqual(frozen.items, frozenset(("line",)))

    def test_structural_json_and_duplicate_keys(self):
        """Reject malformed JSON and retain the duplicate field location."""
        self.path.write_text('{"schema_version": 1,')
        with self.assertRaises(ContractError) as context:
            load_mission(self.path)
        self.assertEqual(context.exception.diagnostic.code, "invalid_json")
        self.path.write_text(
            '{"schema_version":1,"id":"m","frame":{"registration":"e","altitude":"world_up"},'
            '"items":[{"id":"turn","type":"arc","radius_m":50,"radius_m":60}]}'
        )
        with self.assertRaises(ContractError) as context:
            load_mission(self.path)
        error = context.exception.diagnostic
        self.assertEqual((error.code, error.path, error.item_id),
                         ("duplicate_key", "$.items[0].radius_m", "turn"))

    def test_wrong_versions_and_extra_fields(self):
        """Enforce both integer versions and field whitelists."""
        mission = self.sample_mission([{"id": "x", "type": "hover", "at": [0, 0, 60], "seconds": 2}])
        profile = json.loads((EXAMPLES / "mc-forward.profile.json").read_text())
        for version in (2, True, 1.0, "1"):
            with self.subTest(version=version):
                self.assert_structural(load_mission, dict(mission, schema_version=version),
                                       "unsupported_version", "$.schema_version")
                self.assert_structural(load_profile, dict(profile, profile_version=version),
                                       "unsupported_version", "$.profile_version")
        self.assert_structural(load_mission, dict(mission, platform="multirotor"),
                               "unknown_field", "$.platform")
        self.assert_structural(load_mission, {"schema_version": 2, "future": []},
                               "unsupported_version", "$.schema_version")
        self.assert_structural(load_profile, dict(profile, heading={"type": "fixed", "heading_deg": 0,
                                                                    "yaw": 0}),
                               "unknown_field", "$.heading.yaw")
        self.assert_structural(load_profile, dict(profile, terminal="orbit"),
                               "invalid_value", "$.terminal")
        self.assert_structural(load_mission, dict(mission, frame={"registration": "earth",
                                                                "altitude": "agl"}),
                               "invalid_value", "$.frame.altitude")

    def test_missing_fields_duplicate_ids_and_unknown_types(self):
        """Handle unknown commands and enforce IDs across nesting levels."""
        segment = {"id": "leg", "type": "line", "from": [0, 0, 60], "to": [1, 0, 60]}
        self.assert_structural(load_mission,
                               self.sample_mission([segment, {"id": "loop", "type": "circuit",
                                                             "laps": 1, "segments": [segment, segment]}]),
                               "duplicate_id", "$.items[1].segments[0].id", "leg")
        self.assert_structural(load_mission, self.sample_mission([{"id": "x", "type": "teleport"}]),
                               "unknown_item_type", "$.items[0].type", "x")
        self.assert_structural(load_mission, self.sample_mission([{"id": "x", "type": "line"}]),
                               "missing_field", "$.items[0].from", "x")
        self.assert_structural(load_mission,
                               self.sample_mission([dict(segment, aircraft="fixed_wing")]),
                               "unknown_field", "$.items[0].aircraft", "leg")
        profile = json.loads((EXAMPLES / "mc-forward.profile.json").read_text())
        del profile["cancel"]
        self.assert_structural(load_profile, profile, "missing_field", "$.cancel")

    def test_numeric_types_and_dimensions(self):
        """Refuse numeric booleans, strings and malformed ENU vectors."""
        item = {"id": "h", "type": "hover", "at": [0, 0, 60], "seconds": 2}
        for at, code, path in (
            ([1, 2], "invalid_dimension", "$.items[0].at"),
            ([0, 0, True], "invalid_type", "$.items[0].at[2]"),
            (["0", 0, 60], "invalid_type", "$.items[0].at[0]"),
            ({"x": 0, "y": 0, "z": 60}, "invalid_type", "$.items[0].at"),
        ):
            with self.subTest(at=at):
                self.assert_structural(load_mission, self.sample_mission([dict(item, at=at)]),
                                       code, path, "h")
        self.assert_structural(load_mission, self.sample_mission([dict(item, seconds=True)]),
                               "invalid_type", "$.items[0].seconds", "h")

    def test_nonfinite_and_float_overflow(self):
        """Reject JSON constants and numbers outside the representable range."""
        item = {"id": "h", "type": "hover", "at": [0, 0, 60], "seconds": 2}
        for number in (float("nan"), float("inf"), float("-inf"), 10 ** 400):
            with self.subTest(number=number):
                self.assert_structural(load_mission, self.sample_mission([dict(item, seconds=number)]),
                                       "nonfinite_number", "$.items[0].seconds", "h")
        raw = json.dumps(self.sample_mission([dict(item, seconds="overflow")]))
        self.path.write_text(raw.replace('"overflow"', "1e999"))
        with self.assertRaises(ContractError) as context:
            load_mission(self.path)
        self.assertEqual((context.exception.diagnostic.code, context.exception.diagnostic.path),
                         ("nonfinite_number", "$.items[0].seconds"))

    def test_parameter_ranges(self):
        """Check orbit direction, arc and hover ranges and lap counts."""
        arc = {"id": "a", "type": "arc", "center_xy": [0, 0], "radius_m": 30,
               "start_deg": 0, "sweep_deg": 100, "z_m": [60, 60]}
        orbit = {"id": "o", "type": "orbit", "center_xy": [0, 0], "radius_m": 30,
                 "start_deg": 0, "direction": "cw", "laps": 1, "z_m": 60}
        hover = {"id": "h", "type": "hover", "at": [0, 0, 60], "seconds": 2}
        for item, field, value, code in (
            (arc, "radius_m", 0, "invalid_range"), (arc, "sweep_deg", 0, "invalid_range"),
            (arc, "sweep_deg", 360, "invalid_range"), (arc, "sweep_deg", -361, "invalid_range"),
            (orbit, "direction", "north", "invalid_value"), (orbit, "laps", 0, "invalid_range"),
            (orbit, "laps", 1.5, "invalid_type"), (orbit, "laps", True, "invalid_type"),
            (hover, "seconds", -2, "invalid_range"), (hover, "seconds", 0, "invalid_range"),
        ):
            with self.subTest(item=item["type"], field=field, value=value):
                self.assert_structural(load_mission, self.sample_mission([dict(item, **{field: value})]),
                                       code, f"$.items[0].{field}", item["id"])

    def test_rounded_sequence_open_and_closed_counts(self):
        """Require one pass on open groups and enough vertices on closed groups."""
        base = {"id": "r", "type": "rounded_waypoints", "closed": False, "laps": 1,
                "radius_m": 200, "vertices": [[0, 0, 60], [1, 0, 60]]}
        load_mission(self.write(self.sample_mission([base])))
        for item, path in ((dict(base, laps=2), "$.items[0].laps"),
                           (dict(base, closed=True), "$.items[0].vertices")):
            self.assert_structural(load_mission, self.sample_mission([item]),
                                   "invalid_range", path, "r")

    def test_bad_speed_type_and_positive_range(self):
        """Treat malformed speed fields as loader failures."""
        base = json.loads((EXAMPLES / "fw-forward.profile.json").read_text())
        for update, field, code in (
            ({"target_mps": True}, "target_mps", "invalid_type"),
            ({"max_mps": 0}, "max_mps", "invalid_range"),
            ({"max_mps": None}, "max_mps", "invalid_type"),
            ({"kind": "speed"}, "kind", "invalid_value"),
        ):
            speed = dict(base["speed"], **update)
            self.assert_structural(load_profile, dict(base, speed=speed), code, f"$.speed.{field}")

    def test_platform_policies_and_stable_diagnostic_order(self):
        """Report all policy conflicts in field order, leaving inputs intact."""
        mission = _mission("earth-rectangle")
        raw = json.loads((EXAMPLES / "fw-forward.profile.json").read_text())
        raw.update(guidance="continuous_holonomic", heading={"type": "path_tangent"},
                   speed={"kind": "ground_horizontal", "target_mps": 5, "max_mps": 4},
                   entry="acquire_first_waypoint", terminal="hold", cancel="brake_to_hold")
        profile = load_profile(self.write(raw))
        results = validate_semantics(mission, profile, FW)
        self.assertEqual(results, validate_semantics(mission, profile, FW))
        self.assertEqual(
            [d.path for d in results],
            ["$.guidance", "$.heading.type", "$.speed.kind", "$.speed.target_mps",
             "$.entry", "$.terminal", "$.cancel"],
        )
        self.assertEqual(results[3].code, "speed_exceeds_maximum")
        self.assertEqual(profile, load_profile(self.path))
        self.assertEqual(mission, _mission("earth-rectangle"))

    def test_executor_profile_rejections_and_platform_mismatch(self):
        """A theoretical MC capability does not authorize an executor policy."""
        mission = _mission("earth-rectangle")
        profile = _profile("mc-forward")
        limited = replace(MC, heading={"fixed"}, speed=(), navigation_source=(),
                          entry=(), terminal=(), cancel=())
        results = validate_semantics(mission, profile, limited)
        self.assertEqual([result.required_capability for result in results], [
            "heading:path_tangent", "speed:ground_horizontal", "navigation_source:simulator",
            "entry:first_tangent", "terminal:end_simulation", "cancel:brake_to_hold",
        ])
        (mismatch,) = validate_semantics(mission, profile, FW)
        self.assertEqual((mismatch.code, mismatch.path), ("platform_mismatch", "$.platform"))

    def test_deferred_items_cannot_be_enabled_by_executor(self):
        """Recognize future shapes and diagnose item IDs deterministically."""
        vtol = _mission("deferred-vtol-example")
        diagnostics = validate_semantics(vtol, _profile("fw-forward"), FW)
        self.assertEqual([(d.code, d.item_id) for d in diagnostics], [
            ("deferred_item", "lift"), ("deferred_item", "transition-out"),
            ("deferred_item", "transition-in"), ("deferred_item", "land"),
        ])
        for kind in ("spline", "survey", "repeat", "branch", "speed_change",
                     "altitude_profile", "rotate_in_place"):
            with self.subTest(kind=kind):
                placeholder = load_mission(self.write(self.sample_mission([{"id": "x", "type": kind}])))
                (error,) = validate_semantics(placeholder, _profile("fw-forward"),
                                              replace(FW, items=FW.items | {kind}))
                self.assertEqual((error.code, error.path, error.required_capability),
                                 ("deferred_item", "$.items[0].type", f"items:{kind}"))

    def test_deferred_heading_names(self):
        """Recognize reserved heading policies with actionable diagnostics."""
        mission = _mission("earth-rectangle")
        document = json.loads((EXAMPLES / "mc-forward.profile.json").read_text())
        for kind in ("look_at", "explicit"):
            with self.subTest(kind=kind):
                profile = load_profile(self.write(dict(document, heading={"type": kind})))
                (error,) = validate_semantics(mission, profile, MC)
                self.assertEqual((error.code, error.required_capability),
                                 ("deferred_heading", f"heading:{kind}"))

    def test_geometry_is_not_compiled_or_certified(self):
        """Validate a disconnected circuit at the authoring level only."""
        race = json.loads((EXAMPLES / "earth-racetrack.mission.json").read_text())
        race["items"][0]["segments"][2]["from"] = [999, 999, 123]
        mission = load_mission(self.write(race))
        self.assertEqual(validate_semantics(mission, _profile("fw-forward"), FW), ())

    def test_stdlib_only_import_and_explicit_file_access(self):
        """Run the loader with Python site packages and environment disabled."""
        program = (
            "import sys; sys.path.insert(0, sys.argv[1]); "
            "from webot_package.mission_contract import load_mission; "
            "assert load_mission(sys.argv[2]).id == 'earth-rectangle'; "
            "assert not {'controller','rclpy','numpy','yaml'}.intersection(sys.modules)"
        )
        path = EXAMPLES / "earth-rectangle.mission.json"
        subprocess.run([sys.executable, "-B", "-I", "-S", "-c", program, str(PACKAGE), str(path)],
                       check=True)
        with patch.object(Path, "read_text", autospec=True, return_value=path.read_text()) as read:
            load_mission(path)
        read.assert_called_once_with(path, encoding="utf-8")
