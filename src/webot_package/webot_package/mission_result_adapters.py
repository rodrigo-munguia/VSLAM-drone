"""Source-specific mappings for native aerial mission telemetry."""

from math import atan2, cos, hypot, isfinite, sin, sqrt

PHASES = {
    "grounded_preparation": "grounded_preparation", "vertical_takeoff": "vertical_ascent",
    "vertical_land": "landing_descent", "touchdown_settling": "grounded_settling", "landed": "terminal",
    "initial_hold": "initialization", "takeoff": "initialization",
    "acquire": "entry_acquisition", "accelerate": "acceleration",
    "tracking": "moving_tracking", "approach": "stop_approach",
    "braking": "braking", "abort_braking": "braking",
    "settling": "stationary_settling", "hover": "stationary_hold",
    "heading_prepare": "heading_preparation", "hold": "terminal_hold",
    "terminal_hold": "terminal_hold", "terminal": "terminal",
    "fault_braking": "braking",
}
EVENTS = {
    "grounded_ready": "grounded_ready", "takeoff_started": "takeoff_started",
    "takeoff_completed": "takeoff_completed", "landing_started": "landing_started",
    "landing_motor_cutoff": "landing_motor_cutoff", "grounded_confirmed": "grounded_confirmed",
    "landing_completed": "landing_completed",
    "mission_started": "experiment_started", "path_acquired": "entry_acquired",
    "altitude_acquired": "altitude_acquired", "entry_acquired": "entry_acquired",
    "segment_entered": "segment_transition", "lap_completed": "lap_completed",
    "block_started": "moving_block_started", "block_completed": "moving_block_completed",
    "action_started": "stationary_action_started", "action_completed": "stationary_action_completed",
    "hover_started": "valid_hover_started", "hover_interrupted": "hover_interrupted",
    "heading_prepare_started": "heading_preparation_started",
    "heading_prepared": "heading_preparation_completed",
    "mission_completed": "mission_completed", "cancelled": "cancellation_observed",
    "fault": "fault_detected", "failed": "fault_detected", "mission_failed": "fault_detected",
    "overspeed_guard": "fault_detected", "hold_established": "hold_established",
    "terminal": "terminal", "mission_terminal": "terminal",
    "approach_started": "stop_approach_started", "endpoint_capture_started": "endpoint_capture_started",
}
DIAGNOSTICS = {"authority", "altitude"}


def number(value):
    if type(value) not in (int, float) or not isfinite(value):
        raise ValueError("expected finite number")
    return value


def vector(value, length):
    if not isinstance(value, (list, tuple)) or len(value) != length:
        raise ValueError(f"expected vector of length {length}")
    return [number(v) for v in value]


def select_adapter(metadata, first_state, manifest):
    kind = metadata.get("record")
    if kind == "mission_metadata" and (not first_state or first_state["record"] == "mission_tick"):
        return "fixed-wing"
    if kind == "metadata" and metadata.get("profile", {}).get("platform") == "multirotor":
        executor = metadata.get("executor") or manifest.get("executor")
        if first_state and first_state["record"] == "tick":
            reference = first_state.get("reference") or {}
            inferred = ("unified" if "sequence" in reference and "acceleration" in reference
                        else "velocity" if "segment_id" in reference and "command_enu" in first_state
                        else None)
            if inferred is None or executor is not None and inferred != executor:
                raise ValueError("ambiguous native multirotor reference representation")
            executor = inferred
        if executor in ("velocity", "unified"):
            return executor
    raise ValueError("unsupported or ambiguous native telemetry format")


def quaternion(value):
    """Convert a verified row-major SO(3) matrix to active XYZW."""
    m = vector(value, 9)
    columns = [m[i::3] for i in range(3)]
    if any(abs(sum(a*b for a, b in zip(x, y)) - (i == j)) > 1e-5
           for i, x in enumerate(columns) for j, y in enumerate(columns)):
        raise ValueError("non-orthonormal committed orientation")
    if sum(m[i]*(m[3+(i+1)%3]*m[6+(i+2)%3]-m[3+(i+2)%3]*m[6+(i+1)%3])
           for i in range(3)) < 0:
        raise ValueError("reflected committed orientation")
    trace = m[0]+m[4]+m[8]
    if trace > 0:
        scale = 2*sqrt(1+trace)
        q = [(m[7]-m[5])/scale, (m[2]-m[6])/scale, (m[3]-m[1])/scale, scale/4]
    else:
        i = max(range(3), key=lambda i: m[4*i])
        j, k = (i+1)%3, (i+2)%3
        scale = 2*sqrt(1+m[4*i]-m[4*j]-m[4*k])
        q = [0]*4
        q[i], q[j], q[k], q[3] = scale/4, (m[3*j+i]+m[3*i+j])/scale, (m[3*k+i]+m[3*i+k])/scale, (m[3*k+j]-m[3*j+k])/scale
    norm = hypot(*q)
    return [v/norm for v in q]


def attitude_quaternion(rpy):
    r, p, y = (a/2 for a in rpy)
    cr, cp, cy = cos(r), cos(p), cos(y)
    sr, sp, sy = sin(r), sin(p), sin(y)
    q = [sr*cp*cy-cr*sp*sy, cr*sp*cy+sr*cp*sy, cr*cp*sy-sr*sp*cy, cr*cp*cy+sr*sp*sy]
    return [v/hypot(*q) for v in q]


def sample(row, adapter, speed, line):
    kind = row["record"]
    fixed = adapter == "fixed-wing"
    fault = kind == "fault_braking"
    if kind != ("mission_tick" if fixed else "fault_braking" if fault else "tick"):
        raise ValueError("unexpected native state record for adapter")
    reference, progression, stationary, tracking = {}, {}, None, {}
    if fixed:
        time = number(row["webots_time_s"])
        model = row["model"]
        model_state = model["state"]
        position = vector(row["webots_position"], 3)
        velocity = vector(model["ground_velocity"], 3)
        matrix = row["webots_orientation"]
        orientation = {"quaternion_xyzw": quaternion(matrix), "source": "committed_webots_matrix"}
        heading, airspeed = number(model["body_heading"]), number(model_state["airspeed"])
        decision = row.get("guidance") or {}
        cursor = decision.get("progress", {})
        native_phase = cursor.get("status")
        phase = ("moving_tracking" if cursor.get("acquired") else "entry_acquisition") if native_phase == "active" else (
            "terminal" if native_phase in ("complete", "failed") else "unknown")
        tracking = decision.get("tracking") or {}
        projection = tracking.get("projection") or {}
        spatial = projection.get("sample") or {}
        reference = {"kind": "projected_path", "position_enu_m": spatial.get("position"),
                     "tangent_en": spatial.get("tangent"),
                     "active_speed_target_mps": (row.get("command") or {}).get("airspeed")}
        progression = {"committed_m": cursor.get("committed_s"), "projected_m": cursor.get("projected_s"),
                       "section_index": cursor.get("section"), "lap_index": cursor.get("lap"),
                       "segment_index": cursor.get("segment"), "laps_completed": cursor.get("completed_laps"),
                       "segment_id": spatial.get("segment_id"), "item_id": spatial.get("source_item_id")}
        if max((number(row.get(key, 0)) for key in
                ("position_error_m", "orientation_error_rad", "field_error_m")), default=0) > 1e-5:
            raise ValueError("native fixed-wing pose commit failed alignment")
        provenance = {"position": "committed_webots_pose", "velocity": "kinematic_model",
                      "heading": "kinematic_model", "sampling": "committed_post_step",
                      "model_time_s": model_state["time_s"]}
        extra = {"model_position_enu_m": model_state["position"], "model_pose_error_m": row.get("position_error_m"),
                 "model_pose_angle_error_rad": row.get("orientation_error_rad"),
                 "pose_time_error_s": row.get("time_error_s"), "wind_axis_bank_rad": model_state["bank"],
                 "fixed_wing_model": {key: model_state.get(key) for key in (
                     "flight_path_angle", "alpha", "air_course")} | {key: model.get(key) for key in (
                     "airspeed_rate", "air_course_rate", "flight_path_rate", "effective_load",
                     "stall_ratio", "stall_margin_ok", "limitations")}}
        if row.get("wind") is not None:
            extra["wind"] = row["wind"]
            if "actual_airspeed_mps" in row["wind"]:
                extra["nominal_state_airspeed_mps"] = airspeed
                airspeed = number(row["wind"]["actual_airspeed_mps"])
        if tracking.get("wind_reference") is not None:
            reference["wind_reference"] = tracking["wind_reference"]
        cross_track = projection.get("cross_track")
        # Native fixed-wing altitude error is desired minus model altitude, at projected progress.
        altitude_error = position[2]-spatial["position"][2] if spatial.get("position") else None
    else:
        time = number(row["time"] if fault else row["state_time"])
        position, velocity = vector(row["position"], 3), vector(row["velocity"], 3)
        attitude = vector(row["attitude"], 3)
        orientation = {"quaternion_xyzw": attitude_quaternion(attitude), "rpy_rad": attitude,
                       "source": "simulator_imu_reconstructed"}
        heading, airspeed = attitude[2], None
        native_phase = "fault_braking" if fault else row.get("phase")
        phase = PHASES.get(native_phase, "unknown")
        spatial = row.get("reference") or {}
        projection = row.get("projection") or {}
        projected = projection.get("sample") or {}
        mixed = row.get("mixed") or {}
        command = row.get("command_enu")
        unified = adapter == "unified"
        if not fault and (("sequence" in spatial and "acceleration" in spatial) != unified
                          or not unified and "segment_id" not in spatial):
            raise ValueError("sample reference format conflicts with selected native adapter")
        reference = {"kind": "time_dependent" if unified else "spatial_lookahead",
                     "position_enu_m": spatial.get("position"), "tangent_en": spatial.get("tangent"),
                     "velocity_enu_mps": spatial.get("velocity") if unified else None,
                     "acceleration_enu_mps2": spatial.get("acceleration") if unified else None,
                     "heading_rad": row.get("heading_ref"),
                     "lookahead_m": spatial.get("s") if not unified else None,
                     "scheduled_path_m": spatial.get("progress") if unified and phase in {
                         "acceleration", "moving_tracking", "braking", "terminal_hold"
                     } and native_phase != "abort_braking" else None,
                     "horizontal_velocity_command_mps": hypot(*command) if command is not None else None,
                     "horizontal_velocity_command_enu_mps": command,
                     "yaw_rate_command_rad_s": row.get("yaw_command"),
                     "active_speed_target_mps": mixed.get("active_target_mps") if phase in {
                         "acceleration", "moving_tracking", "stop_approach"
                     } else None}
        progression = {"block_index": mixed.get("block"), "committed_m": row.get("progress"),
                       "cumulative_committed_m": mixed.get("cumulative_progress_m"),
                       "projected_m": projected.get("s"), "laps_completed": row.get("laps"),
                       "projection_segment_id": projected.get("segment_id"),
                       "segment_id": projected.get("segment_id"),
                       "reference_segment_id": spatial.get("segment" if unified else "segment_id"),
                       "item_id": mixed.get("item_id") if mixed else projected.get("source_item_id"),
                       "reference_item_id": spatial.get("source_item" if unified else "source_item_id")}
        if mixed.get("stationary_position") is not None:
            stationary = {k: mixed.get(k) for k in ("stationary_position", "horizontal_error_m",
                          "altitude_error_m", "gate_valid", "settling_s", "hover_seconds", "valid_hover_s",
                          "arrival_heading_rad", "next_heading_rad", "action_index")}
        provenance = {"position": "simulator_gps", "velocity": "simulator_gps",
                      "heading": "simulator_imu", "sampling": "pre_command_observation"}
        extra = {"body_angular_velocity_rad_s": row.get("body_angular_velocity"),
                 "gyro_body_z_rad_s": row.get("yaw_rate"),
                 "horizontal_reference_diagnostics": row.get("reference_headroom"),
                 "horizontal_accel_requested_mps2": row.get("controller_accel_requested")}
        cross_track = projection.get("cross_track")
        altitude_error = position[2]-spatial["position"][2] if spatial.get("position") else None

    ground = hypot(*velocity[:2])
    course = atan2(velocity[1], velocity[0]) if ground >= 1e-6 else None
    ref_heading = reference.get("heading_rad")
    if fault:
        reference["kind"] = None
    result = {"record": "state", "native_record": kind, "native_line": line, "simulation_time_s": time,
              "native_tick": row.get("tick"), "position_enu_m": position, "velocity_enu_mps": velocity,
              "orientation": orientation, "heading_rad": heading, "ground_course_rad": course,
              "ground_horizontal_mps": ground, "ground_total_mps": hypot(*velocity),
              "vertical_mps": velocity[2], "airspeed_mps": airspeed, "state_provenance": provenance,
              "native_phase": native_phase, "phase": phase, "reference": reference,
              "progression": progression, "stationary": stationary, **extra}
    if "ground_contact" in (row.get("mixed") or {}):
        result["ground_contact"] = row["mixed"]["ground_contact"]
        result["motors_armed"] = row["mixed"]["motors_armed"]
    reference["requested_speed_mps"], reference["speed_kind"] = speed.get("target_mps"), speed.get("kind")
    measured_speed = {"air_total": airspeed, "ground_horizontal": ground}.get(reference["speed_kind"])
    target = reference["requested_speed_mps"]
    result["errors"] = {
        "cross_track_m": cross_track, "altitude_actual_minus_reference_m": altitude_error,
        "speed_actual_minus_cruise_mps": measured_speed-target if measured_speed is not None and target is not None else None,
        "heading_error_rad": wrap(heading-ref_heading) if ref_heading is not None else None,
        "velocity_heading_error_rad": wrap(course-heading) if ground >= 2 else None,
    }
    return result


def wrap(angle):
    return atan2(sin(angle), cos(angle))


def native_events(row, sample):
    fixed = row["record"] == "mission_tick"
    raw = (row.get("guidance") or {}).get("events", []) if fixed else row.get("events", [])
    additional = (row.get("mixed") or {}).get("events", [])
    for evidence in [*raw, *additional]:
        details = {"event": evidence} if isinstance(evidence, str) else evidence
        name = details["event"]
        progress = sample["progression"]
        yield {"record": "event", "kind": EVENTS.get(name, "native_event"), "native_kind": name,
               "simulation_time_s": sample["simulation_time_s"], "native_line": sample["native_line"],
               "native_tick": sample["native_tick"], "native_record": row["record"],
               "block_index": details.get("block", progress.get("block_index")),
               "item_id": details.get("item", progress.get("item_id")), "evidence": details,
               "segment_id": progress.get("segment_id"), "laps_completed": progress.get("laps_completed")}
