"""Compare the matched atmospheric captures and epoch-registered estimator outputs."""
from bisect import bisect_right
from collections import Counter, defaultdict, deque
import importlib.util
from itertools import pairwise, zip_longest
import json
from math import degrees, dist, hypot, sqrt, acos, isfinite
from pathlib import Path
import re
from statistics import mean
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/"tools/analysis"))
from characterize_mission_motion import conjugate, relative, rotate, rotation_vector, rpy, statistics
from validate_mission_a4a import plot
from validate_payload_ros import verify


def read_module(name,path):
    spec = importlib.util.spec_from_file_location(name,path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


compare = read_module("prior_comparison",ROOT/"docs/vslam-fw-a6b1a/assess.py")
clearance = read_module("prior_clearance",ROOT/"docs/vslam-fw-a6b0/assess.py").clearance
# The preflight coordinate registration matches the existing cruise audit.
ENABLE = 4
CUTOFF = 7
NSEC = 1_000_000_000


def rows(path):
    with path.open() as stream:
        for row in map(json.loads,stream):
            if row["record"] == "mission_tick":
                yield row


def paircheck(left,right):
    fields = ("webots_position","webots_orientation","model","wind","command","guidance")
    differences = defaultdict(int)
    ticks = 0
    for a,b in zip_longest(rows(left),rows(right)):
        assert a and b and a["tick"] == b["tick"]
        ticks += 1
        for field in fields:
            if a[field] != b[field]:
                differences[field] += 1
    terminals = []
    for path in (left,right):
        with path.open() as stream:
            terminals.append(json.loads(deque(stream,maxlen=1)[0]))
    return dict(ticks=ticks, fields=list(fields), differences=dict(differences),
                terminals=terminals, exact=not differences and terminals[0]==terminals[1])


def motion(path):
    data = []
    laser, camera_steps, rotations = [], [], []
    gyro_white, accel_white = [], []
    pose_error, beam_error = 0.0,0.0
    phases = []
    preparation = []
    progress = []
    old_camera = None
    prior = None
    for row in rows(path):
        t = row["webots_time_s"]
        payload = row["payload"]
        ah = payload["actual"]["ahrs"]
        roll,pitch,_ = map(degrees,rpy(ah["quaternion_xyzw"]))
        omega = 0.0
        if prior:
            old_t, old_ah = prior
            omega = degrees(hypot(*rotation_vector(relative(old_ah["quaternion_xyzw"],
                                ah["quaternion_xyzw"]))))/(t-old_t)
        prior = t, ah
        w = row["wind"]
        model = row["model"]
        p = row["guidance"]["progress"]
        phase = (p["lap"],p["segment"])
        progress.append(p["committed_s"])
        if ENABLE-3 <= t <= ENABLE:
            preparation.append(w["ground_velocity_enu_mps"])
        if not phases or phases[-1][1:] != phase:
            phases.append((t,*phase))
        data.append(dict(t=t, roll=roll,pitch=pitch,omega=omega,
                         tilt=degrees(acos(max(-1,min(1,rotate(ah["quaternion_xyzw"],(0,0,1))[2])))),
                         body_roll=degrees(model["body_roll"]),body_pitch=degrees(model["body_pitch"]),
                         gust=hypot(*w["gust_enu_mps"]),turbulence=hypot(*w["turbulence_enu_mps"]),
                         mean_wind=hypot(*w["mean_wind_enu_mps"]),air=row["webots_position"],ahrs=ah,
                         stall=model["stall_ratio"], airspeed=w["actual_airspeed_mps"],
                         response_limit=bool(w["response_saturation"]),
                         bank=degrees(model["state"]["bank"]),speed=hypot(*w["ground_velocity_enu_mps"][:2]),
                         travel=degrees(payload["relative_travel_rad"]),
                         slew=degrees(payload["relative_rate_rad_s"] or 0.0),
                         rate_limit=payload["rate_limited"],travel_limit=payload["travel_limited"]))
        for errors in payload["pose_errors"].values():
            pose_error = max(pose_error,*errors.values())
        beam_error = max(beam_error,abs(payload["beam_error"]))
        sensor = row.get("sensors",{})
        if "imu_truth" in row:
            gyro_white.append(hypot(*row["imu_truth"]["gyro"]["white"]))
            accel_white.append(hypot(*row["imu_truth"]["accel"]["white"]))
        if sensor.get("laser",{}).get("valid"):
            laser.append((t,sensor["laser"]["range_m"]))
        if sensor.get("camera",{}).get("valid"):
            c = payload["actual"]["camera"]
            if old_camera:
                camera_steps.append(dist(c["position_m"],old_camera["position_m"]))
                rotations.append(degrees(hypot(*rotation_vector(relative(
                    old_camera["quaternion_xyzw"],c["quaternion_xyzw"])))))
            old_camera = c
    result = {key:statistics([r[key] for r in data]) for key in
              ("roll","pitch","omega","tilt","travel","slew","speed","airspeed","stall","bank","gust","turbulence")}
    averages = [mean(v[axis] for v in preparation) for axis in range(3)]
    result.update(phases=phases, preparation_velocity_enu_mps=averages,
                  preparation_velocity_max_deviation_mps=max(dist(v,averages) for v in preparation),
                  minimum_committed_progress_step_m=min(b-a for a,b in pairwise(progress)),
                  completed_laps=max(r["guidance"]["progress"]["completed_laps"] for r in rows(path)), max_pose_error=pose_error, max_beam_error=beam_error,
                  laser=statistics([v for _,v in laser]), camera_translation_m=statistics(camera_steps),
                  camera_rotation_deg=statistics(rotations),
                  rate_limit_ticks=sum(r["rate_limit"] for r in data),
                  travel_limit_ticks=sum(r["travel_limit"] for r in data))
    result.update(gyro_white_norm_rad_s=statistics(gyro_white),
                  accel_white_norm_mps2=statistics(accel_white),
                  response_limit_ticks=sum(r["response_limit"] for r in data))
    return result,data,laser


def global_metrics(estimated, truth):
    measurements = compare.metrics(estimated,truth)
    measurements["east_endpoint_m"] = measurements.pop("cross_endpoint_m")
    measurements["north_endpoint_m"] = measurements.pop("along_endpoint_m")
    return measurements


def estimator(run, loaded, data, phases, start, terminal):
    odom, truth, aiding, stats = loaded
    assert all(isfinite(v) for row in odom.values() for v in row["xyz"]+row["body_velocity"])
    pose = compare.interpolator({t:r["xyz"] for t,r in odom.items()})
    actual = compare.interpolator(truth)
    velocity = compare.interpolator({t:r["body_velocity"] for t,r in odom.items()})
    native_velocity = {}
    for a,c,b in zip(data,data[1:],data[2:]):
        v = [(q-p)/(b["t"]-a["t"]) for p,q in zip(a["ahrs"]["position_m"],b["ahrs"]["position_m"])]
        native_velocity[round(c["t"]*NSEC)] = rotate(conjugate(c["ahrs"]["quaternion_xyzw"]),v)
    body_truth = compare.interpolator(native_velocity)
    cutoff = CUTOFF*NSEC
    ticks = sorted(set(range(start,terminal,32_000_000)) | {cutoff,terminal})
    errors = [(t/NSEC,dist(pose(t),actual(t))) for t in ticks]
    relative_errors = [(t/NSEC,dist(compare.subtract(pose(t),pose(cutoff)),
                                    compare.subtract(actual(t),actual(cutoff)))) for t in ticks if t>=cutoff]
    log = (run/"components.log").read_text()
    handover = next(line for line in log.splitlines() if "Mode2 status event=handover_completed" in line)
    status = dict(re.findall(r'(\w+)=([^ ]+)',handover))
    assert int(status["t_cut_ns"])==cutoff and max(aiding)<cutoff
    assert int(status["last_fused_ns"])<cutoff and int(status["fused"])>0 and status["ready"]=="1"
    initial = next(l.split("Historical velocity init ",1)[1] for l in log.splitlines()
                   if "Historical velocity init" in l)
    enu = tuple(map(float,re.search(r'enu_mps=\(([^)]+)',initial)[1].split(",")))
    public = tuple(map(float,re.search(r'public_body_mps=\(([^)]+)',initial)[1].split(",")))
    with (run/"events.jsonl").open() as stream:
        events = list(map(json.loads,stream))
    tracks = [r for r in events if r["kind"]=="tracks"]
    images = {r["k"] for r in events if r["kind"]=="image"}
    received = Counter(r["kind"] for r in events)
    default = next(r for r in events if r["kind"]=="aiding_default")
    assert default["duration_s"] == 3.0 and default["cutoff_ns"] == cutoff
    matches = [r for r in tracks if r["features"]+r["anchors"]>0]
    boundaries = [t for t,_,_ in phases]
    def phase(t):
        _,lap,segment = phases[bisect_right(boundaries,t)-1]
        return ("turn" if segment%2 else "straight",f"lap_{lap+1}")

    group = defaultdict(list)
    by_segment = defaultdict(list)
    for t,error in errors:
        for key in phase(t):
            group[key].append(error)
        _,lap,segment = phases[bisect_right(boundaries,t)-1]
        by_segment[(lap,segment)].append(t)
    segment_results = {}
    for (lap, segment), times in by_segment.items():
        stamps = [round(t*NSEC) for t in times]
        if len(stamps) < 2:
            continue
        origin = stamps[0]
        segment_results[f"lap_{lap+1}_segment_{segment}"] = dict(
            window_s=[times[0],times[-1]],
            error=statistics([dist(pose(t),actual(t)) for t in stamps]),
            relative_endpoint_m=dist(compare.subtract(pose(stamps[-1]),pose(origin)),
                                    compare.subtract(actual(stamps[-1]),actual(origin))))
    phase_matches = defaultdict(int)
    for row in matches:
        for key in phase(row["k"]/NSEC):
            phase_matches[key]+=1
    std = lambda ticks: sqrt(mean(dist(velocity(t),body_truth(t))**2 for t in ticks))
    auto = [t for t in ticks if t>=cutoff]
    jumps = []
    for left,right in pairwise(sorted(odom)):
        if left < start or right > terminal:
            continue
        step = dist(pose(left),pose(right))
        gt_step = dist(actual(left),actual(right))
        jumps.append(dict(time_s=right/NSEC, interval_s=(right-left)/NSEC,
                          estimate_step_m=step, truth_step_m=gt_step,
                          mission_phase=phase(right/NSEC)))
    jumps.sort(key=lambda item: item["estimate_step_m"]-item["truth_step_m"],reverse=True)
    stats.update(largest_pose_steps=jumps[:5], window_s=[start/NSEC,terminal/NSEC],
                 startup=global_metrics([pose(t) for t in ticks],[actual(t) for t in ticks]),
                 autonomous=global_metrics([compare.subtract(pose(t),pose(cutoff)) for t in auto],
                                               [compare.subtract(actual(t),actual(cutoff)) for t in auto]),
                 error_at_cutoff_m=dist(pose(cutoff),actual(cutoff)),
                 autonomous_body_velocity_rmse_mps=std(auto), handover=status,
                 initial_velocity_diagnostic=initial, initial_enu_mps=enu,
                 synthetic_xy_emitted=len(aiding), replay_observer_counts=dict(received),
                 initial_body_velocity_error_mps=dist(public,body_truth(ENABLE*NSEC)),
                 output_span_s=[min(odom)/NSEC,max(odom)/NSEC],
                 largest_odom_gap_s=max(b-a for a,b in pairwise(sorted(odom)))/NSEC,
                 largest_match_gap_s=max((b["k"]-a["k"] for a,b in pairwise(matches)),default=0)/NSEC,
                 tracked_packet_count=len(tracks), matched_packet_count=len(matches),
                 tracks_with_corresponding_images=sum(r["k"] in images for r in tracks),
                 phase_error_stats={k:statistics(v) for k,v in group.items()},
                 phase_matched_packets=dict(phase_matches), segment_results=segment_results,
                 numerical_failure_lines=[l for l in log.splitlines()
                      if re.search(r'\b(nonfinite|non-finite|numerical failure|singular)\b',l,re.I)])
    return stats, errors,relative_errors,tracks, [(pose(t),actual(t)) for t in ticks[::8]]


def main(directory, output):
    tags = ("rigid","stabilized")
    paths = {tag:directory/tag/"flight.jsonl" for tag in tags}
    result = {"aircraft_parity":paircheck(*paths.values()),"runs":{}}
    loaded = {tag:compare.load(directory/tag/"estimator") for tag in tags}
    start = max(max(min(odom),min(gt)) for odom,gt,_,_ in loaded.values())
    terminal = min(min(max(odom),max(gt)) for odom,gt,_,_ in loaded.values())
    panels = []
    errors, relative_errors, rotations, lasers, features, paths_panel = [],[],[],[],[],[]
    for tag in tags:
        summary, series, laser = motion(paths[tag])
        estimates, err,rel,tracks,trajectory = estimator(
            directory/tag/"estimator",loaded[tag],series,summary["phases"],start,terminal)
        sensor_evidence = directory/tag/"sensor-verification.json"
        sensor_report = (json.loads(sensor_evidence.read_text()) if sensor_evidence.is_file()
                         else verify(paths[tag],directory/tag/"flight-bag"))
        with paths[tag].open() as stream:
            native = json.loads(stream.readline())
        result["runs"][tag] = dict(motion=summary,clearance=clearance(paths[tag],ENABLE),
                                  estimator=estimates,sensor=sensor_report,
                                  imu_profile=native["sensors"]["imu"],
                                  mount=native["payload"]["configuration"]["mount"],
                                  disturbance=native["disturbance"],
                                  disturbance_response=native["disturbance_response"])
        rotations.append((tag,[(r["t"],r["omega"]) for r in series[::16]]))
        lasers.append((tag,laser[::5]))
        errors.append((tag,err[::5]))
        relative_errors.append((tag,rel[::5]))
        features.append((tag,[(r["k"]/NSEC,r["features"]+r["anchors"]) for r in tracks[::8]]))
        for axis in ("roll","pitch"):
            panels.append((f"{tag} {axis} (deg)",[(key,[(r["t"],r[key]) for r in series[::16]])
                           for key in ("body_"+axis,axis)],False))
        paths_panel.append((f"{tag} estimated and registered truth ENU",[
           ("estimate",[(p[0],p[1]) for p,_ in trajectory]),
           ("truth",[(p[0],p[1]) for _,p in trajectory])],True))
        if tag=="rigid":
            panels.append(("Mean wind, gust and turbulence (m/s)",[(key,[(r["t"],r[key]) for r in series[::16]])
                           for key in ("mean_wind","gust","turbulence")],False))
            panels.append(("Aircraft and payload AHRS ENU",[
                ("aircraft",[(r["air"][0],r["air"][1]) for r in series[::32]]),
                ("AHRS",[(r["ahrs"]["position_m"][0],r["ahrs"]["position_m"][1]) for r in series[::32]])],True))
    phases = result["runs"]["rigid"]["motion"]["phases"]
    markers = [("turn entry",[(t,1 if s%2 else 0) for t,_,s in phases]),
               ("enable / cutoff",[(ENABLE,0),(ENABLE,1),(CUTOFF,1),(CUTOFF,0)]),
               ("lap",[(t,lap) for t,lap,_ in phases])]
    panels.extend([("Payload angular speed (deg/s)",rotations,False),
                   ("Laser slant range (m)",lasers,False),
                   ("Mission phase boundaries (s)",markers,False),
                   ("Position error (m)",errors,False),("Relative error from 7 s (m)",relative_errors,False),
                   ("Matched features and anchors per packet",features,False)])
    handover_series = []
    for tag in tags:
        h = result["runs"][tag]["estimator"]["handover"]
        time_s = int(h["t0_ns"])/NSEC+float(h["elapsed_s"])
        handover_series.append((tag,[(time_s,0),(time_s,1)]))
    panels.append(("Actual handover instants (s)",handover_series,False))
    plot(output/"motion-and-estimation.svg","FW-A6-FINAL · Matched atmospheric flights",panels)
    plot(output/"paths.svg","FW-A6-FINAL · Estimated and registered ground-truth paths",paths_panel)
    (output/"validation.json").write_text(json.dumps(result,indent=2,allow_nan=False)+"\n")


if __name__ == "__main__":
    main(Path(".fw-a6-final-data"),Path(__file__).resolve().parent)
