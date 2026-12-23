"""Offline normalization for native aerial mission JSONL telemetry."""

import argparse
from collections import Counter
from contextlib import ExitStack
from dataclasses import asdict
from hashlib import sha256
from itertools import chain
import json
from math import dist, hypot, isfinite, sqrt
from pathlib import Path
from struct import iter_unpack, pack, unpack
from tempfile import TemporaryFile

from .mission_contract import load_mission
from .mission_geometry import Boundary, VerticalAction, compile_mission
from .mission_result_adapters import DIAGNOSTICS, EVENTS, native_events, number, sample, select_adapter

VERSION = 1
STATES = {"tick", "mission_tick", "fault_braking"}
TERMINALS = {"terminal", "mission_terminal"}
STATUS = {"complete": "complete", "cancelled": "cancelled", "failed": "runtime_failure",
          "validation_failed": "validation_failure", "validation_failure": "validation_failure"}
CANDIDATES = {
    "initial_acquisition": {"initialization", "entry_acquisition"},
    "active_moving_tracking": {"moving_tracking"},
    "intentional_stationary_observation": {"stationary_hold"},
    "after_initial_acquisition": {"acceleration", "moving_tracking", "stop_approach",
                                  "stationary_settling", "stationary_hold", "heading_preparation"},
    "braking_and_terminal_hold": {"braking", "terminal_hold"},
}
ERRORS = {
    "cross_track_m": "m", "altitude_actual_minus_reference_m": "m",
    "speed_actual_minus_cruise_mps": "m/s", "heading_error_rad": "rad",
    "velocity_heading_error_rad": "rad",
}


def dump(data):
    return json.dumps(data, separators=(",", ":"), allow_nan=False)


def decode(raw):
    def finite(value):
        return number(float(value))
    obj = json.loads(raw, parse_float=finite, parse_constant=finite)
    if not isinstance(obj, dict):
        raise ValueError("record is not an object")
    return obj


def records(source, digest, quality):
    for line, raw in enumerate(source, 1):
        digest.update(raw)
        try:
            if raw.strip():
                yield line, decode(raw)
        except (ValueError, UnicodeError) as error:
            quality.mark("nonfinite_value" if isinstance(error, ValueError)
                         and str(error) == "expected finite number" else "invalid_json", line)


class Quality:
    def __init__(self):
        self.counts = Counter()
        self.examples = {}
        self.records = Counter()
        self.available = set()

    def mark(self, code, evidence=None, count=1):
        self.counts[code] += count
        examples = self.examples.setdefault(code, [])
        if evidence is not None and len(examples) < 5:
            examples.append(evidence)


class ErrorStats:
    """Online moments. Exact absolute p95 uses a temporary eight-byte-per-sample spool."""

    def __init__(self, files, percentile=False):
        self.count, self.total, self.squares, self.peak = 0, 0.0, 0.0, 0.0
        self.spool = files.enter_context(TemporaryFile()) if percentile else None

    def add(self, value):
        if value is None:
            return
        value = number(value)
        self.count += 1
        self.total += value
        self.squares += value*value
        self.peak = max(self.peak, abs(value))
        if self.spool is not None:
            self.spool.write(pack(">d", abs(value)))

    def percentile_95(self):
        # Big-endian positive IEEE754 ordering equals numeric ordering. Select
        # nearest rank one byte at a time with 256 counters and bounded blocks.
        rank = (95*self.count+99)//100
        prefix = b""
        for digit in range(8):
            self.spool.seek(0)
            counts = [0]*256
            while block := self.spool.read(64*1024):
                for (value,) in iter_unpack("8s", block):
                    if value.startswith(prefix):
                        counts[value[digit]] += 1
            for value, count in enumerate(counts):
                if rank <= count:
                    prefix += bytes([value])
                    break
                rank -= count
        return unpack(">d", prefix)[0]

    def result(self, units):
        n = self.count
        return {"units": units, "count": n, "mean_signed": self.total/n if n else None,
                "rms": sqrt(self.squares/n) if n else None, "max_absolute": self.peak if n else None,
                "p95_absolute": self.percentile_95() if n and self.spool is not None else None}


class Timeline:
    def __init__(self, output):
        self.output = output
        self.current = None
        self.count = 0

    def add(self, state, adjacent):
        key = (state["phase"], state["native_phase"], state["progression"].get("block_index"),
               state["progression"].get("item_id"))
        now = state["simulation_time_s"]
        if self.current and self.current["key"] == key and adjacent:
            self.current["last_sample_s"] = now
            return
        if self.current:
            self.close(now if adjacent else self.current["last_sample_s"])
        self.current = {"key": key, "start_s": now, "last_sample_s": now,
                        "native_line": state["native_line"]}

    def close(self, end):
        p = self.current
        if not p:
            return
        phase, native, block, item = p.pop("key")
        self.output("interval", {"record": "interval", **p, "end_s": end, "phase": phase,
                    "native_phase": native, "block_index": block, "item_id": item,
                    "evidence": "native_guidance_cursor" if native in {"active", "complete", "failed"}
                    and phase != "unknown" and phase != "braking" else "native_sample_phase"})
        self.count += 1
        self.current = None


def hash_file(path):
    digest = sha256()
    with Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(1024*1024), b""):
            digest.update(block)
    return digest.hexdigest()


def geometry(path):
    compiled = compile_mission(load_mission(path))
    entries = []
    for entry in compiled.entries:
        if isinstance(entry, (Boundary, VerticalAction)):
            entries.append({"kind": entry.kind, **asdict(entry)})
        else:
            entries.append({"kind": "moving_block", "length_m": entry.length,
                            "markers": [asdict(m) for m in entry.markers],
                            "sections": [{"laps": section.laps, "closed": section.closed,
                                          "segments": [{**asdict(segment),
                                                        "primitive": type(segment.geometry).__name__.lower()}
                                                       for segment in section.segments]}
                                         for section in entry.sections]})
    return {"frame": asdict(compiled.frame), "entries": entries}


def source_info(native, manifest, mission, quality):
    fixed = native.get("record") == "mission_metadata"
    hashes = ({key: native.get(f"{key}_sha256") for key in ("mission", "profile")}
              if fixed else native.get("hashes", {}))
    profile = native.get("profile", {})
    frame = manifest.get("frame") or (
        {"registration": native.get("registration"), "altitude": native.get("altitude_datum")} if fixed
        else {"registration": "earth-aerial", "altitude": "world_up"} if native else {})
    info = {
        "mission_id": native.get("mission_id") or manifest.get("mission_id"),
        "profile_id": native.get("profile_id") or profile.get("id") or manifest.get("profile_id"),
        "input_hashes": hashes, "inputs": manifest.get("inputs", {}),
        "frame": frame, "heading": profile.get("heading") or manifest.get("heading"),
        "speed": profile.get("speed") or manifest.get("speed", {}),
        "configuration": manifest.get("configuration"), "resolved": native,
        "environment": native.get("environment") or manifest.get("environment"),
        "environment_sha256": native.get("environment_sha256") or native.get("world_sha256"),
        "invocation": manifest.get("runtime", {}).get("invocation"),
        "pacing": native.get("mode") or manifest.get("runtime", {}).get("mode"),
        "render": manifest.get("runtime", {}).get("render"),
        "source_revision": manifest.get("source_revision"),
    }
    if manifest and manifest.get("version") is None:
        quality.mark("missing_manifest_version")
    if manifest.get("version") not in (None, VERSION):
        raise ValueError("unsupported manifest version")
    if manifest.get("platform") and native and manifest["platform"] != (
            "fixed_wing" if fixed else profile.get("platform")):
        quality.mark("manifest_native_conflict", "platform")
    for key, value in (("heading", profile.get("heading")), ("speed", profile.get("speed"))):
        if value and manifest.get(key) and manifest[key] != value:
            quality.mark("manifest_native_conflict", key)
    if fixed and manifest.get("frame") and any(
            manifest["frame"].get(key) != native.get(field) for key, field in
            (("registration", "registration"), ("altitude", "altitude_datum"))):
        quality.mark("manifest_native_conflict", "frame")
    if fixed:
        info["heading"] = info["heading"] or {"type": "aircraft_managed"}
        if not info["speed"]:
            info["speed"] = {"kind": "air_total"}
    resolved = manifest.get("resolved", {})
    for key, value in native.items():
        if key in resolved and resolved[key] != value:
            quality.mark("manifest_native_conflict", key)
    for key in ("mission_id", "profile_id"):
        if manifest.get(key) and info[key] != manifest[key]:
            quality.mark("manifest_native_conflict", key)
    payload_hashes = {"payload": "mount_source", "payload_assembly": "assembly_source",
                      "payload_attachment": "attachment_source"}
    for key in ("mission", "profile", "aircraft_config", "disturbance", "disturbance_response",
                *payload_hashes, "sensors", "imu_profile"):
        entry = info["inputs"].get(key, {})
        expected, stated = hashes.get(key), entry.get("sha256")
        if key in ("disturbance", "disturbance_response"):
            expected = (native.get(key) or {}).get("sha256")
        elif key in payload_hashes:
            expected = ((native.get("payload") or {}).get(payload_hashes[key]) or {}).get("sha256")
        elif key == "sensors":
            expected = ((native.get("sensors") or {}).get("sensor_source") or {}).get("sha256")
        elif key == "imu_profile":
            expected = (((native.get("sensors") or {}).get("imu") or {}).get("source") or {}).get("sha256")
        if expected and stated and expected != stated:
            quality.mark("manifest_native_conflict", f"{key} hash")
        path = mission if key == "mission" and mission is not None else entry.get("path")
        expected = expected or stated
        if path:
            try:
                current = hash_file(path)
            except OSError:
                quality.mark("input_unavailable", key)
                continue
            if expected and current != expected:
                quality.mark("input_hash_mismatch", key)
            elif key == "mission" and expected:
                try:
                    info["geometry"] = geometry(path)
                    info["geometry_source"] = str(path)
                    info["mission_id"] = info["mission_id"] or load_mission(path).id
                except (ValueError, OSError, KeyError, TypeError):
                    quality.mark("geometry_unavailable", key)
    info.setdefault("geometry", None)
    return info


def terminal_info(native, manifest, quality, last, committed, active, completed, fault):
    row, _, time = native or ({}, None, None)
    native_status = row.get("status")
    manifest_status, code = manifest.get("status"), manifest.get("exit_status")
    process_outcome = ("complete" if code == 0 else "cancelled" if code == 130 else
                       "validation_failure" if code == 2 and not native else "runtime_failure"
                       if type(code) is int else None)
    observed = STATUS.get(native_status)
    stated = STATUS.get(manifest_status)
    contradiction = (observed is not None and ((stated and stated != observed)
                     or (process_outcome and process_outcome != observed)))
    if not observed and stated and process_outcome and stated != process_outcome:
        contradiction = contradiction or not (stated == "runtime_failure" and process_outcome == "validation_failure")
    contradiction = contradiction or bool(quality.counts["terminal_conflict"])
    if contradiction:
        quality.mark("terminal_conflict", {"native": native_status, "manifest": manifest_status, "exit": code})
    if native is None and process_outcome != "validation_failure" and stated != "validation_failure":
        quality.mark("missing_terminal")
    outcome = ("unknown" if contradiction else observed or ("validation_failure" if
               process_outcome == "validation_failure" or stated == "validation_failure" else
               "incomplete" if native is None else "unknown"))
    return {"outcome": outcome, "native_status": native_status, "manifest_status": manifest_status,
            "process_exit_status": code, "reason": row.get("cause") or manifest.get("validation", {}).get("reason"),
            "simulation_time_s": time,
            "last_state_time_s": last["simulation_time_s"] if last else None,
            "last_committed_progress_m": committed["committed_m"] if committed else None,
            "last_committed_progression": committed,
            "last_completed_action": completed, "active_action": active, "first_fault": fault,
            "native_last_valid_tick": row.get("last_valid_tick"),
            **({key: row.get(key) for key in ("flight_phase", "terminal_context", "motors_armed")}
               if "flight_phase" in row else {})}


def normalize(log, *, manifest=None, mission=None, output=None, window=None):
    """Return a summary and optionally stream separate state, event and interval records."""
    emit = output or (lambda _kind, _record: None)
    quality, digest = Quality(), sha256()
    manifest_data = decode(Path(manifest).read_bytes()) if manifest else {}
    with ExitStack() as files:
        source = files.enter_context(Path(log).open("rb")) if log else iter(())
        stream = iter(records(source, digest, quality))
        # Only the header and first available state are retained. Diagnostics before
        # that state are counted as read and never buffered.
        header_line, native = next(stream, (None, {}))
        first = None
        if native.get("record") in ("metadata", "mission_metadata"):
            quality.records[native["record"]] += 1
        elif native:
            quality.mark("missing_native_metadata", header_line)
            first, native = (header_line, native), {}
        info = source_info(native, manifest_data, mission, quality)
        adapter = None
        if native:
            if native.get("record") == "metadata" and not (
                    native.get("executor") or manifest_data.get("executor")):
                for candidate in stream:
                    _, row = candidate
                    if row.get("record") in DIAGNOSTICS:
                        quality.records[row["record"]] += 1
                    else:
                        first = candidate
                        break
            adapter = select_adapter(native, first[1] if first and first[1].get("record") in STATES else None,
                                     manifest_data)
        elif manifest_data:
            adapter = manifest_data.get("executor")
        info.update(adapter=adapter, adapter_version=VERSION,
                    platform="fixed_wing" if adapter == "fixed-wing" else
                    "multirotor" if adapter in ("velocity", "unified") else None)
        if manifest_data and manifest_data.get("executor", adapter) != adapter:
            quality.mark("manifest_native_conflict", "executor")
        if not manifest:
            quality.mark("manifest_unavailable")
        info["step_s"] = native.get("dt") or native.get("aircraft", {}).get("step_s")
        dt = info["step_s"]
        totals = {key: ErrorStats(files, key in {"cross_track_m", "altitude_actual_minus_reference_m"})
                  for key in ERRORS}
        timeline = Timeline(emit)
        first_state = last = None
        last_tick = None
        count = links = tracked_count = 0
        distance_xy = distance_xyz = speed_sum = max_speed = weighted_speed = covered = 0.0
        altitude_min, altitude_max, tracking_start, tracking_end = None, None, None, None
        phase_durations, event_counts = Counter(), Counter()
        candidate_start = {}
        candidate_last = {}
        candidate_segments = Counter()
        # Run-level candidates are streamed as intervals on closure. Only one
        # pending interval per named candidate is retained.
        active = completed = native_terminal = fault = heading_started = capture_started = None
        active_block = completed_block = None
        hover_seconds = 0.0
        valid_hover_start = valid_hover_last = None

        def close_hover(end, outcome):
            if valid_hover_start is not None:
                emit("interval", {"record": "valid_hover_interval", "item_id": active["item_id"],
                                  "start_s": valid_hover_start, "end_s": end, "outcome": outcome,
                                  "evidence": "native_hover_events"})
        last_completion_keys = set()
        last_lap = committed = None
        expected_actions = [a["item_id"] for a in native.get("mixed_mission", {}).get("actions", [])
                            if a.get("kind") in ("stop", "hover")]
        action_cursor = 0
        moving_items = [a["items"] for a in native.get("mixed_mission", {}).get("actions", [])
                        if a.get("kind") == "move"]

        for line, row in chain((first,) if first else (), stream):
            kind = row.get("record")
            quality.records[str(kind)] += 1
            if kind in TERMINALS:
                if adapter and kind != ("mission_terminal" if adapter == "fixed-wing" else "terminal"):
                    quality.mark("unsupported_record", {"line": line, "record": kind})
                    continue
                if native_terminal:
                    quality.mark("duplicate_terminal", line)
                    if (row.get("status"), row.get("cause")) != (
                            native_terminal[0].get("status"), native_terminal[0].get("cause")):
                        quality.mark("terminal_conflict", line)
                    continue
                native_time = row.get("time")
                if native_time is None and last and row.get("last_valid_tick") == last["native_tick"]:
                    native_time = last["simulation_time_s"]
                if native_time is None:
                    native_time = (row.get("last_valid_state") or {}).get("time_s")
                if native_time is not None:
                    try:
                        native_time = number(native_time)
                    except ValueError:
                        quality.mark("invalid_terminal_time", line)
                        native_time = None
                native_terminal = row, line, native_time
                emit("event", {"record": "event", "kind": "terminal", "native_kind": kind,
                               "native_line": line, "simulation_time_s": native_time, "evidence": row})
                continue
            if kind == "fault":
                fault = fault or {**row, "native_line": line}
                emit("event", {"record": "event", "kind": "fault_detected", "native_kind": kind,
                               "native_line": line, "simulation_time_s": row.get("time"), "evidence": row})
                continue
            if kind in DIAGNOSTICS:
                continue
            if kind not in STATES:
                quality.mark("unsupported_record", {"line": line, "record": kind})
                continue
            if native_terminal:
                quality.mark("state_after_terminal", line)
                continue
            if not adapter:
                quality.mark("unsupported_state", line)
                continue
            try:
                state = sample(row, adapter, info["speed"], line)
            except (KeyError, TypeError, ValueError, OverflowError) as error:
                quality.mark("invalid_state", {"line": line, "detail": str(error)})
                continue
            if adapter == "fixed-wing" and (state.get("pose_time_error_s") or 0) > 1e-7:
                quality.mark("model_sim_time_mismatch", line)
            if state["phase"] == "unknown":
                quality.mark("unmapped_phase", line)
            t, tick = state["simulation_time_s"], state["native_tick"]
            if tick is not None and (type(tick) is not int or tick < 0):
                quality.mark("invalid_state", line)
                continue
            if tick is not None and last_tick is not None and tick <= last_tick:
                quality.mark("duplicate_tick" if tick == last_tick else "out_of_order_tick", line)
                continue
            if last and t <= last["simulation_time_s"]:
                quality.mark("duplicate_time" if t == last["simulation_time_s"] else "out_of_order_time", line)
                continue
            if first_state is None:
                first_state = state
            delta = t-last["simulation_time_s"] if last else None
            adjacent = delta is not None and (dt is None or abs(delta-dt) <= 1e-7)
            if tick is not None and last_tick is not None and tick-last_tick > 1:
                quality.mark("missing_ticks", line, tick-last_tick-1)
                adjacent = False
            if last and not adjacent:
                quality.mark("time_discontinuity", line)
            if adjacent:
                a, b = last["position_enu_m"], state["position_enu_m"]
                distance_xy += dist(a[:2], b[:2])
                distance_xyz += dist(a, b)
                phase_durations[last["phase"]] += delta
                covered += delta
                weighted_speed += (last["ground_horizontal_mps"]+state["ground_horizontal_mps"])*delta/2
                links += 1
            state["relative_time_s"] = t-first_state["simulation_time_s"]
            timeline.add(state, adjacent)
            for key, phases in CANDIDATES.items():
                eligible = state["phase"] in phases
                if key == "after_initial_acquisition" and not native.get("mixed_mission"):
                    eligible = False
                if key in candidate_start and (not adjacent or not eligible):
                    end = t if adjacent else candidate_last[key]
                    emit("interval", {"record": "candidate_interval", "kind": key,
                                      "start_s": candidate_start.pop(key), "end_s": end})
                    candidate_segments[key] += 1
                if eligible:
                    candidate_start.setdefault(key, t)
                    candidate_last[key] = t
            count += 1
            height = state["position_enu_m"][2]
            altitude_min = height if altitude_min is None else min(height, altitude_min)
            altitude_max = height if altitude_max is None else max(height, altitude_max)
            speed = state["ground_horizontal_mps"]
            speed_sum += speed
            max_speed = max(max_speed, speed)
            for values in (state, state["reference"], state["progression"], state["errors"]):
                quality.available.update(key for key, value in values.items() if value is not None)
            if state["progression"].get("committed_m") is not None:
                committed = state["progression"]
            if state["phase"] == "moving_tracking" and (window is None or window[0] <= t <= window[1]):
                tracking_start = t if tracking_start is None else tracking_start
                tracking_end = t
                tracked_count += 1
                for key, value in state["errors"].items():
                    totals[key].add(value)
            emit("state", state)
            for event in native_events(row, state):
                key, item = event["kind"], event["item_id"]
                if key in ("mission_completed", "stationary_action_completed", "moving_block_completed"):
                    identity = (key, item if key == "stationary_action_completed" else
                                event["block_index"] if key == "moving_block_completed" else None)
                    if identity in last_completion_keys:
                        quality.mark("duplicate_completion", line)
                        continue
                    last_completion_keys.add(identity)
                block = event["block_index"]
                if key in ("moving_block_started", "moving_block_completed") and type(block) is int and (
                        0 <= block < len(moving_items) and moving_items[block]):
                    event["item_id"] = moving_items[block][0 if key == "moving_block_started" else -1]
                    event["item_id_source"] = "authored_block_metadata"
                event_counts[key] += 1
                if key == "moving_block_started":
                    active_block = {"kind": "move", "block_index": block, "item_id": event["item_id"],
                                    "start_s": t, "outcome": "interrupted_or_unfinished"}
                elif key == "moving_block_completed":
                    completed_block = {**(active_block or {}), "kind": "move", "block_index": block,
                                       "item_id": event["item_id"], "end_s": t, "outcome": "complete"}
                    active_block = None
                if key == "endpoint_capture_started":
                    capture_started = t
                elif key == "stationary_action_started":
                    if active or expected_actions and (
                            action_cursor >= len(expected_actions) or item != expected_actions[action_cursor]):
                        quality.mark("action_order", line)
                    active = {"item_id": item, "kind": event["evidence"].get("kind"),
                              "start_s": t, "hover_interruptions": 0,
                              "position_enu_m": (state["stationary"] or {}).get("stationary_position"),
                              "authored_hover_s": (state["stationary"] or {}).get("hover_seconds")}
                elif key == "moving_block_completed" and active and capture_started is not None:
                    active.update(capture_s=capture_started, settling_duration_s=t-capture_started,
                                  settled_position_enu_m=state["position_enu_m"],
                                  settled_horizontal_error_m=hypot(
                                      state["position_enu_m"][0]-active["position_enu_m"][0],
                                      state["position_enu_m"][1]-active["position_enu_m"][1])
                                  if active.get("position_enu_m") else None)
                    capture_started = None
                elif key == "valid_hover_started" and active:
                    if valid_hover_start is not None:
                        quality.mark("action_order", line)
                    valid_hover_start = valid_hover_last = t
                    active.setdefault("settling_duration_s", t-active["start_s"])
                elif key == "hover_interrupted" and active:
                    close_hover(t, "interrupted")
                    valid_hover_start = valid_hover_last = None
                    active["hover_interruptions"] += 1
                elif key == "stationary_action_completed":
                    if not active or active["item_id"] != item:
                        quality.mark("action_order", line)
                    else:
                        actual = event["evidence"].get("valid_seconds")
                        if actual is not None:
                            hover_seconds += actual
                            if valid_hover_start is not None and abs(t-valid_hover_start-actual) > 1e-7:
                                quality.mark("hover_duration_conflict", line)
                            close_hover(t, "completed")
                            valid_hover_start = valid_hover_last = None
                        completed = {**active, "end_s": t, "elapsed_s": t-active["start_s"],
                                     "valid_hover_s": actual, "outcome": "complete"}
                        event["action"] = completed
                        action_cursor += 1
                        active = None
                elif key == "heading_preparation_started":
                    heading_started = t
                elif key == "heading_preparation_completed" and heading_started is not None:
                    event["duration_s"] = t-heading_started
                    heading_started = None
                emit("event", event)
            lap = state["progression"].get("laps_completed")
            if lap is not None:
                last_lap = lap
            if active and state["stationary"] and state["phase"] == "stationary_hold":
                active["last_observed_valid_hover_s"] = state["stationary"]["valid_hover_s"]
                if valid_hover_start is not None and state["stationary"].get("gate_valid"):
                    valid_hover_last = t
            last = state
            if tick is not None:
                last_tick = tick
        if last:
            timeline.close(last["simulation_time_s"])
            for key, start in candidate_start.items():
                emit("interval", {"record": "candidate_interval", "kind": key, "start_s": start,
                                  "end_s": candidate_last[key]})
                candidate_segments[key] += 1
            emit("interval", {"record": "candidate_interval", "kind": "complete_observed_trajectory",
                              "start_s": first_state["simulation_time_s"], "end_s": last["simulation_time_s"]})
            candidate_segments["complete_observed_trajectory"] = 1
        if active:
            close_hover(valid_hover_last, "unfinished")
            active["outcome"] = "interrupted_or_unfinished"
        terminal = terminal_info(native_terminal, manifest_data, quality, last, committed,
                                 active or active_block, completed, fault)
        terminal["last_completed_stationary_action"] = completed
        terminal["last_completed_moving_block"] = completed_block
        if completed_block and (completed is None or completed_block["end_s"] > completed["end_s"]):
            terminal["last_completed_action"] = completed_block
        expected = native.get("mixed_mission", {})
        if native_terminal and last:
            end_tick = terminal["native_last_valid_tick"]
            if end_tick is not None and end_tick != last_tick:
                quality.mark("terminal_state_mismatch", end_tick)
            end_time = terminal["simulation_time_s"]
            if end_time is not None and end_time < last["simulation_time_s"] - 1e-7:
                quality.mark("terminal_state_mismatch", end_time)
        if terminal["outcome"] == "complete" and (not event_counts["mission_completed"] or active or
                expected and event_counts["stationary_action_completed"] != expected["stationary_actions"] or
                expected and event_counts["moving_block_completed"] != expected["moving_blocks"]):
            quality.mark("incomplete_progression")
        first_s = first_state["simulation_time_s"] if first_state else None
        last_s = last["simulation_time_s"] if last else None
        info.update(native_log=str(log) if log else None, native_log_sha256=digest.hexdigest() if log else None,
                    manifest=str(manifest) if manifest else None)
        unavailable = sorted({"airspeed_mps", "body_angular_velocity_rad_s", "scheduled_path_m",
                              "active_speed_target_mps", "cross_track_m", "heading_error_rad",
                              "projected_m", "committed_m", "block_index", "cumulative_committed_m",
                              "position_enu_m", "orientation", "velocity_enu_mps"} - quality.available)
        advisory = {"manifest_unavailable", "input_unavailable", "geometry_unavailable"}
        bad = set(quality.counts) - advisory
        classification = ("invalid" if count == 0 and terminal["outcome"] != "validation_failure" else
                          "partial" if bad or terminal["outcome"] in ("incomplete", "unknown") else
                          "valid_complete" if terminal["outcome"] == "complete" else "valid_unsuccessful")
        return {
            "version": VERSION, "experiment": info, "terminal": terminal,
            "time": {"origin_s": first_s, "first_state_s": first_s, "last_state_s": last_s,
                     "observed_duration_s": last_s-first_s if count else None,
                     "covered_duration_s": covered if count else None,
                     "mission_duration_s": terminal["simulation_time_s"]-first_s if count and
                     terminal["simulation_time_s"] is not None and terminal["simulation_time_s"] >= first_s else None,
                     "phase_durations_s": dict(phase_durations), "candidate_interval_counts": dict(candidate_segments),
                     "active_moving_s": sum(phase_durations[p] for p in
                                            ("acceleration", "moving_tracking", "stop_approach")),
                     "stationary_s": sum(phase_durations[p] for p in
                                         ("stationary_settling", "stationary_hold", "heading_preparation")),
                     "acquisition_s": sum(phase_durations[p] for p in ("initialization", "entry_acquisition")),
                     "braking_and_terminal_hold_s": sum(phase_durations[p] for p in ("braking", "terminal_hold"))},
            "trajectory": {"state_count": count, "adjacent_pairs": links,
                           "horizontal_travel_m": distance_xy if links else None,
                           "spatial_travel_m": distance_xyz if links else None,
                           "net_displacement_m": dist(first_state["position_enu_m"],last["position_enu_m"]) if count else None,
                           "minimum_altitude_m": altitude_min, "maximum_altitude_m": altitude_max,
                           "max_ground_horizontal_mps": max_speed if count else None,
                           "sample_mean_ground_horizontal_mps": speed_sum/count if count else None,
                           "time_mean_ground_horizontal_mps": weighted_speed/covered if covered else None},
            "progression": {"authored_moving_distance_m": native.get("length", native.get("path_length_m")),
                            "completed_moving_blocks": event_counts["moving_block_completed"] if expected else None,
                            "completed_stationary_actions": event_counts["stationary_action_completed"] if expected else None,
                            "completed_laps_last_block": last_lap,
                            "final_committed_progress_m": committed["committed_m"] if committed else None, "completed_lap_events": event_counts["lap_completed"],
                            "completed_authored_hover_s": hover_seconds if expected else None,
                            "event_counts": dict(event_counts)},
            "tracking": {"method": "sample_weighted", "phase": "moving_tracking", "requested_window_s": window,
                         "first_included_s": tracking_start, "last_included_s": tracking_end,
                         "sample_count": tracked_count, "alignment_min_ground_speed_mps": 2,
                         "speed_kind": info["speed"].get("kind"),
                         "metrics": {key: stat.result(ERRORS[key]) for key, stat in totals.items()}},
            "quality": {"classification": classification, "counts": dict(quality.counts),
                        "examples": quality.examples, "native_record_counts": dict(quality.records),
                        "supported_native_record_types": sorted(STATES | TERMINALS | DIAGNOSTICS |
                                                                 {"metadata", "mission_metadata", "fault"}),
                        "available_sample_fields": sorted(quality.available), "unavailable_sample_fields": unavailable,
                        "provenance_unavailable": [key for key in ("geometry", "mission_id", "configuration", "source_revision",
                                                                   "environment", "invocation", "render", "pacing")
                                                   if info.get(key) is None]},
        }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("log", "manifest", "mission", "summary", "states", "events", "intervals"):
        parser.add_argument(f"--{name}", type=Path)
    parser.add_argument("--window", nargs=2, type=float, metavar=("START_S", "END_S"))
    args = parser.parse_args(argv)
    if not args.log and not args.manifest:
        parser.error("provide --log or a validation-only --manifest")
    if args.window and (not all(map(isfinite, args.window)) or args.window[0] > args.window[1]):
        parser.error("window must contain finite increasing bounds")
    paths = [(kind, path) for kind, path in (("summary", args.summary), ("state", args.states),
                                              ("event", args.events), ("interval", args.intervals)) if path]
    if len({path.resolve() for _, path in paths}) != len(paths):
        parser.error("output paths must be distinct")
    created = []
    try:
        with ExitStack() as files:
            streams = {}
            for kind, path in paths:
                streams[kind] = files.enter_context(path.open("x", encoding="utf-8"))
                created.append(path)
            def emit(kind, record):
                if kind in streams:
                    streams[kind].write(dump({"version": VERSION, **record})+"\n")
            result = normalize(args.log, manifest=args.manifest, mission=args.mission,
                               output=emit, window=args.window)
            document = json.dumps(result, indent=2, allow_nan=False)+"\n"
            if "summary" in streams:
                streams["summary"].write(document)
            else:
                print(document, end="")
    except (OSError, ValueError, TypeError, KeyError, OverflowError) as error:
        for path in created:
            path.unlink(missing_ok=True)
        parser.exit(2, f"{parser.prog}: {error}\n")
    return int(result["quality"]["classification"] in ("invalid", "partial"))


if __name__ == "__main__":
    raise SystemExit(main())
