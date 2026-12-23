"""Deterministic contracts from the native velocity, unified and fixed-wing record layouts."""

from hashlib import sha256
import json
from math import pi, sqrt
from pathlib import Path

import pytest

from webot_package.mission_result_adapters import attitude_quaternion, quaternion
from webot_package.mission_results import main, normalize


def metadata(executor="velocity"):
    return {"record": "metadata", "executor": executor, "dt": 1, "length": 20,
            "profile": {"platform": "multirotor", "id": "test-profile",
                        "speed": {"kind": "ground_horizontal", "target_mps": 2, "max_mps": 4}}}


def mc(t, *, xy=(0, 0), altitude=45, phase="tracking", event=None, mixed=None, unified=False):
    reference = ({"position": [10, 0, 44], "segment": "line", "source_item": "leg",
                  "sequence": t, "time": t, "velocity": [2, 0, 0], "acceleration": [0, 0, 0],
                  "progress": 12} if unified else
                 {"position": [10, 0, 44], "segment_id": "line", "source_item_id": "leg",
                  "s": 10, "tangent": [1, 0]})
    row = {"record": "tick", "tick": t, "state_time": t, "position": [*xy, altitude],
           "velocity": [2, 0, 0], "attitude": [0, 0, 0], "heading_ref": 0, "phase": phase,
           "reference": reference, "projection": {"sample": {"s": 4, "segment_id": "line",
           "source_item_id": "leg"}, "cross_track": xy[1]}, "progress": 3,
           "laps": 0, "events": [event] if event else []}
    if not unified:
        row["command_enu"] = [3, 0]
    if mixed:
        row["mixed"] = mixed
    return row


def terminal(t, status="complete"):
    return {"record": "terminal", "time": t, "status": status, "cause": "native reason"}


def write(path, rows):
    path.write_text("".join(json.dumps(row)+"\n" for row in rows))
    return path


def collect(path, **options):
    out = {"state": [], "interval": [], "event": []}
    result = normalize(path, output=lambda kind, record: out[kind].append(record), **options)
    return result, out


def test_straight_actual_reference_timing_metrics_and_hash(tmp_path):
    trace = write(tmp_path/"a", [metadata(), mc(3), mc(4, xy=(2, 0)), mc(5, xy=(4, 0),
                  altitude=48, event="mission_completed"), terminal(5)])
    result, out = collect(trace)
    assert result["experiment"]["native_log_sha256"] == sha256(trace.read_bytes()).hexdigest()
    assert result["version"] == 1 and result["quality"]["classification"] == "valid_complete"
    assert result["time"]["origin_s"] == 3 and result["time"]["observed_duration_s"] == 2
    assert result["trajectory"]["horizontal_travel_m"] == 4
    assert result["trajectory"]["spatial_travel_m"] == pytest.approx(2+sqrt(13))
    assert out["state"][0]["position_enu_m"] == [0, 0, 45]
    assert out["state"][0]["reference"]["position_enu_m"] == [10, 0, 44]
    error = result["tracking"]["metrics"]["altitude_actual_minus_reference_m"]
    assert error["mean_signed"] == 2 and error["rms"] == pytest.approx(sqrt(6))
    assert error["p95_absolute"] == error["max_absolute"] == 4
    assert result["tracking"]["metrics"]["speed_actual_minus_cruise_mps"]["rms"] == 0
    assert [r["kind"] for r in out["event"]] == ["mission_completed", "terminal"]


def test_circular_distance_is_chord_sum(tmp_path):
    points = [(1,0), (0,1), (-1,0), (0,-1), (1,0)]
    rows = [mc(i+1, xy=p, event="mission_completed" if i == 4 else None) for i,p in enumerate(points)]
    result, _ = collect(write(tmp_path/"a", [metadata(), *rows, terminal(5)]))
    assert result["trajectory"]["horizontal_travel_m"] == pytest.approx(4*sqrt(2))
    assert result["trajectory"]["net_displacement_m"] == 0


def test_clock_gaps_and_nonfinite_diagnostics_not_interpolated(tmp_path):
    trace = write(tmp_path/"a", [metadata(), mc(1), mc(1), mc(4, xy=(40,0)), mc(3),
                               {"record":"altitude","time":4,"z":float("inf")}, terminal(5,"failed")])
    result, out = collect(trace)
    assert len(out["state"]) == 2 and result["trajectory"]["horizontal_travel_m"] is None
    assert result["quality"]["counts"]["missing_ticks"] == 2
    for code in ("duplicate_tick","out_of_order_tick","nonfinite_value","time_discontinuity"):
        assert result["quality"]["counts"][code] == 1
    assert result["terminal"]["outcome"] == "runtime_failure"


def test_variable_rate_speed_weighting(tmp_path):
    header = metadata()
    header.pop("dt")
    a, b, c = mc(1), mc(2), mc(3, event="mission_completed")
    c["state_time"] = 5
    c["velocity"] = [6,0,0]
    result, _ = collect(write(tmp_path/"a",[header,a,b,c,terminal(5)]))
    assert result["trajectory"]["sample_mean_ground_horizontal_mps"] == pytest.approx(10/3)
    assert result["trajectory"]["time_mean_ground_horizontal_mps"] == 3.5


def test_unified_schedule_is_separate_from_actual_and_committed(tmp_path):
    header = metadata("unified")
    header.pop("executor")
    result, out = collect(write(tmp_path/"a", [header, mc(1,unified=True,event="mission_completed"), terminal(1)]))
    s = out["state"][0]
    assert result["experiment"]["adapter"] == "unified"
    assert s["reference"]["scheduled_path_m"] == 12
    assert s["progression"]["projected_m"] == 4 and s["progression"]["committed_m"] == 3
    assert s["reference"]["velocity_enu_mps"] == [2,0,0]


def test_fixed_inclined_committed_pose_air_total_and_orientation(tmp_path):
    matrix = [0,-1,0,1,0,0,0,0,1]
    header = {"record":"mission_metadata","aircraft":{"step_s":1},"registration":"earth-aerial",
              "altitude_datum":"world_up","path_length_m":12}
    row = {"record":"mission_tick","tick":0,"webots_time_s":0,
           "webots_position":[0,1,46],"webots_orientation":matrix,"position_error_m":0,
           "model":{"state":{"position":[0,1,46],"airspeed":13,"time_s":0,"bank":0},
                    "ground_velocity":[0,12,5],"body_heading":pi/2},
           "guidance":{"events":["mission_started","mission_completed"],
                       "progress":{"status":"complete","acquired":True,"completed_laps":0}}}
    end = {"record":"mission_terminal","status":"complete","last_valid_tick":0}
    result,out = collect(write(tmp_path/"a",[header,row,end]))
    s = out["state"][0]
    assert s["position_enu_m"] == [0,1,46] and s["state_provenance"]["velocity"] == "kinematic_model"
    assert s["ground_horizontal_mps"] == 12 and s["ground_total_mps"] == s["airspeed_mps"] == 13
    assert s["orientation"]["quaternion_xyzw"] == pytest.approx(attitude_quaternion([0,0,pi/2]))
    assert quaternion([1,0,0,0,-1,0,0,0,-1]) == [1,0,0,0]
    assert result["experiment"]["speed"]["kind"] == "air_total"


def test_mixed_progression_and_cancelled_partial_hover(tmp_path):
    header = metadata()
    header["mixed_mission"] = {"moving_blocks":2,"stationary_actions":2}
    names = [
        ("tracking",0,"leg","block_started"),
        ("settling",0,"inspect","action_started"),
        ("hover",0,"inspect","hover_started"),
        ("hover",0,"inspect","hover_interrupted"),
        ("hover",0,"inspect","hover_started"),
        ("heading_prepare",0,"inspect","action_completed"),
        ("heading_prepare",0,"inspect","heading_prepare_started"),
        ("accelerate",1,"leg-two","heading_prepared"),
        ("tracking",1,"leg-two","block_started"),
        ("hover",1,"partial","action_started"),
    ]
    rows = []
    for i,(phase,block,item,event) in enumerate(names,1):
        evidence = {"event":event,"item":item,"block":block}
        if event.startswith("action"):
            evidence["kind"] = "hover"
        if event == "action_completed":
            evidence["valid_seconds"] = 3.0
        mixed = {"block":block,"item_id":item,"stationary_position":[0,0,45],
                 "valid_hover_s":1,"hover_seconds":3,"events":[evidence]}
        rows.append(mc(i,phase=phase,mixed=mixed))
    result, out = collect(write(tmp_path/"a",[header,*rows,terminal(11,"cancelled")]))
    assert result["terminal"]["outcome"] == "cancelled"
    assert result["terminal"]["active_action"]["item_id"] == "partial"
    assert result["terminal"]["last_completed_action"]["hover_interruptions"] == 1
    assert result["progression"]["completed_authored_hover_s"] == 3
    assert not any(e["kind"] == "mission_completed" for e in out["event"])
    assert any(e.get("duration_s") == 1 for e in out["event"] if e["kind"] == "heading_preparation_completed")


def test_conflict_incomplete_and_protected_output(tmp_path):
    path = write(tmp_path/"a",[metadata(),mc(1,event="mission_completed"),terminal(1)])
    manifest = tmp_path/"manifest"
    manifest.write_text(json.dumps({"version":1,"status":"cancelled","exit_status":130}))
    result,_ = collect(path,manifest=manifest)
    assert result["terminal"]["outcome"] == "unknown"
    assert result["quality"]["counts"]["terminal_conflict"] == 1
    original = path.read_bytes()
    with pytest.raises(SystemExit):
        main(["--log",str(path),"--summary",str(path)])
    assert path.read_bytes() == original
    path.write_bytes(original.splitlines(keepends=True)[0]+original.splitlines(keepends=True)[1]+b'{"record":')
    result,_ = collect(path)
    assert result["terminal"]["outcome"] == "incomplete"
    assert result["quality"]["classification"] == "partial"


def test_input_hash_and_verified_geometry(tmp_path):
    mission = Path(__file__).resolve().parents[3]/"docs/fixtures/vslam-mission-a4a/east.mission.json"
    header = metadata()
    header["hashes"] = {"mission":sha256(mission.read_bytes()).hexdigest()}
    path = write(tmp_path/"a",[header,mc(1,event="mission_completed"),terminal(1)])
    result,_ = collect(path,mission=mission)
    assert result["experiment"]["geometry"]["entries"][0]["sections"][0]["segments"][0]["primitive"] == "line"
    tampered = tmp_path/"mission"
    tampered.write_bytes(mission.read_bytes()+b" ")
    result,_ = collect(path,mission=tampered)
    assert result["experiment"]["geometry"] is None
    assert result["quality"]["counts"]["input_hash_mismatch"] == 1


def test_unsupported_native_format(tmp_path):
    path = write(tmp_path/"a",[{"record":"metadata","profile":{"platform":"unknown"}}])
    with pytest.raises(ValueError,match="unsupported"):
        normalize(path)


def test_validation_manifest_can_exist_without_native_log(tmp_path):
    manifest = tmp_path/"validation.json"
    manifest.write_text(json.dumps({"version": 1, "executor": "velocity", "status": "validation_failed",
                                    "exit_status": 2, "validation": {"reason": "unsupported action"}}))
    result = normalize(None, manifest=manifest)
    assert result["terminal"]["outcome"] == "validation_failure"
    assert result["terminal"]["reason"] == "unsupported action"
    assert result["trajectory"]["state_count"] == 0
    assert result["quality"]["classification"] == "valid_unsuccessful"


def test_duplicate_completion_and_fault_preserve_last_committed_progress(tmp_path):
    repeated = mc(2, event="mission_completed")
    row = {"record": "fault_braking", "time": 3, "position": [1,0,45],
           "velocity": [0,0,0], "attitude": [0,0,0]}
    result, out = collect(write(tmp_path/"a",[metadata(), mc(1,event="mission_completed"),
                                               repeated, row, terminal(4,"failed")]))
    assert len([r for r in out["event"] if r["kind"] == "mission_completed"]) == 1
    assert result["terminal"]["last_committed_progress_m"] == 3
    assert result["quality"]["counts"]["duplicate_completion"] == 1
