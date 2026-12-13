#!/usr/bin/env python3
"""Run deterministic calm-air FW-A1 guidance fixtures and report tracking."""

from argparse import ArgumentParser
from bisect import bisect_left
from dataclasses import asdict, dataclass, replace
import json
from math import atan, atan2, degrees, radians, sqrt
from pathlib import Path
from statistics import fmean

from webot_package.fixed_wing_guidance import initialize, prepare, update
from webot_package.fixed_wing_model import GRAVITY, Config, EnvelopeError, step, trim_state
from webot_package.mission_contract import Frame, Item, Mission, Speed, load_mission, load_profile
from webot_package.mission_geometry import compile_mission


ROOT = Path(__file__).resolve().parents[2]
EXAMPLES = ROOT / "docs" / "contracts" / "examples"
AIRCRAFT = Config()
# Targets chosen before final fixture evaluation.
STRAIGHT_RMS_M = 0.5
ORBIT_RMS_M = 1.0
CIRCUIT_RMS_M = 3.0
CIRCUIT_MAX_M = 8.0
ALTITUDE_RMS_M = 0.5
ACQUISITION_LIMIT_S = 20.0
SETTLED_WARMUP_S = 8.0
POST_CAPTURE_S = 2.0


def make_mission(name, *items):
    """Build small normalized authoring fixtures without loading unrelated files."""
    return Mission(1, name, Frame("test-enu", "world_up"), items)


def line(name, start, end):
    """Build a single authored moving line."""
    return Item(name, "line", (("from", start), ("to", end)))


def orbit(name, radius, direction="ccw"):
    """Build a two-lap orbit with eastbound entry for CCW and westbound for CW."""
    return make_mission(name, Item("circle", "orbit", (
        ("center_xy", (0.0, 0.0)), ("radius_m", radius), ("start_deg", -90.0),
        ("direction", direction), ("laps", 2), ("z_m", 60.0),
    )))


def _large_circuit():
    radius = 160.0

    def half_turn(name, center, angle):
        return Item(name, "arc", (("center_xy", center), ("radius_m", radius),
                                 ("start_deg", angle), ("sweep_deg", 180), ("z_m", (60, 60))))

    segments = (
        line("south", (-170, -radius, 60), (170, -radius, 60)),
        half_turn("east-turn", (170, 0), -90),
        line("north", (170, radius, 60), (-170, radius, 60)),
        half_turn("west-turn", (-170, 0), 90),
    )
    return make_mission("large-circuit", Item("laps", "circuit", (("laps", 2),), segments))


def profile_at(speed):
    """Use the canonical FW profile with an explicit target and ceiling."""
    profile = load_profile(EXAMPLES / "fw-forward.profile.json")
    return replace(profile, speed=Speed("air_total", speed, min(25.0, speed + 1.0)))


def _entry(plan, lateral=0.0, course_error=0.0, bank=0.0):
    sample = plan.path.evaluate(0.0)
    east, north = sample.tangent
    state = trim_state(
        plan.aircraft,
        position=(sample.position[0] - north * lateral,
                  sample.position[1] + east * lateral, sample.altitude),
        airspeed=plan.profile.speed.target_mps,
        air_course=atan2(north, east) + radians(course_error),
        bank=radians(bank),
    )
    return state


@dataclass(frozen=True)
class Fixture:
    """One reproducible mission, profile and initial perturbation."""

    name: str
    mission: Mission
    speed: float
    lateral: float = 0.0
    course_error: float = 0.0
    bank: float = 0.0


def fixtures():
    """Return numerical scenarios in the documented reporting order."""
    straight = make_mission("straight", line("east", (0, 0, 60), (320, 0, 60)))
    rectangle = load_mission(EXAMPLES / "earth-rectangle.mission.json")
    race = load_mission(EXAMPLES / "earth-racetrack.mission.json")
    altitude = make_mission(
        "altitude", line("level-in", (0, 0, 60), (100, 0, 60)),
        line("climb", (100, 0, 60), (260, 0, 72)),
        line("descent", (260, 0, 72), (420, 0, 60)),
        line("level-out", (420, 0, 60), (520, 0, 60)),
    )
    crossing = make_mission("crossing", Item("crossing", "rounded_waypoints", (
        ("closed", False), ("laps", 1), ("radius_m", 65.0),
        ("vertices", ((-250, -190, 60), (250, 190, 60), (-250, 190, 60), (250, -190, 60))),
    )))
    bank = degrees(atan(15 ** 2 / (GRAVITY * 60)))
    return (
        Fixture("straight", straight, 15.0),
        Fixture("straight-left", straight, 15.0, 10.0, 25.0),
        Fixture("straight-right", straight, 15.0, -10.0, -25.0),
        Fixture("orbit-left", orbit("orbit-left", 60.0), 15.0, bank=-bank),
        Fixture("orbit-right", orbit("orbit-right", 60.0, "cw"), 15.0, bank=bank),
        Fixture("orbit-offset", orbit("orbit-offset", 60.0), 15.0, -8.0, -15.0, -bank),
        Fixture("racetrack", race, 15.0),
        Fixture("rectangle-10", rectangle, 10.0),
        Fixture("rectangle-15", rectangle, 15.0),
        Fixture("rectangle-20", rectangle, 20.0),
        Fixture("circuit-25", _large_circuit(), 25.0),
        Fixture("altitude", altitude, 15.0),
        Fixture("crossing", crossing, 15.0),
    )


def simulate(fixture):
    """Run one closed loop, storing each guidance decision and aircraft snapshot."""
    plan = prepare(compile_mission(fixture.mission), profile_at(fixture.speed), AIRCRAFT)
    state = _entry(plan, fixture.lateral, fixture.course_error, fixture.bank)
    decisions = [initialize(plan, state)]
    budget = int((plan.path.length / fixture.speed * 1.5 + 20.0) / AIRCRAFT.step_s)
    for _ in range(budget):
        current = decisions[-1]
        if current.command is None:
            break
        try:
            snapshot = step(AIRCRAFT, state, current.command)
        except EnvelopeError as error:
            raise RuntimeError(f"{fixture.name} model rejected at {state.time_s:.3f}s: {error}") from error
        state = snapshot.state
        decisions.append(update(plan, snapshot, current.progress))
    return plan, decisions


def error_stats(values):
    """Return absolute error RMS, nearest-rank p95 and maximum."""
    ordered = sorted(abs(value) for value in values)
    if not ordered:
        return None
    return (sqrt(fmean(value ** 2 for value in ordered)),
            ordered[(95 * len(ordered) + 99) // 100 - 1], ordered[-1])


def summarize(plan, decisions):
    """Summarize projected reference, response, event and envelope evidence."""
    tracked = [d for d in decisions if d.tracking is not None]
    final = decisions[-1]
    events = [(d.progress.time_s, event) for d in decisions for event in d.events]
    acquired = next((t for t, event in events if event == "path_acquired"), None)
    settled_start = max(SETTLED_WARMUP_S, acquired + POST_CAPTURE_S) if acquired is not None else None
    tail = [d for d in tracked if settled_start is not None and d.progress.time_s >= settled_start]
    snapshots = [d.tracking.snapshot for d in tracked]
    commands = [d.command for d in decisions if d.command is not None]
    change_times = [b.progress.time_s for a, b in zip(tracked, tracked[1:])
                    if a.tracking.projection.sample.curvature != b.tracking.projection.sample.curvature]
    phases = {name: [] for name in ("acquisition", "transition", "straight", "turn")}
    for row in tracked:
        t = row.progress.time_s
        index = bisect_left(change_times, t - plan.settings.lookahead_s)
        if acquired is None or t < acquired:
            phase = "acquisition"
        elif index < len(change_times) and change_times[index] <= t + plan.settings.lookahead_s:
            phase = "transition"
        else:
            phase = "turn" if row.tracking.projection.sample.curvature else "straight"
        phases[phase].append(row.tracking.projection.cross_track)
    return {
        "status": final.progress.status,
        "failure": final.diagnostic.message if final.diagnostic else None,
        "duration_s": final.progress.time_s,
        "progress_m": final.progress.committed_s,
        "laps": [t for t, event in events if event == "lap_completed"],
        "transitions": sum(event == "segment_entered" for _, event in events),
        "acquired_s": acquired,
        "settled_start_s": settled_start,
        "cross_track_m": error_stats(d.tracking.projection.cross_track for d in tracked),
        "settled_cross_track_m": error_stats(d.tracking.projection.cross_track for d in tail),
        "cross_track_by_phase_m": {name: error_stats(values) for name, values in phases.items()},
        "course_deg": error_stats(degrees(d.tracking.course_error) for d in tracked),
        "settled_course_deg": error_stats(degrees(d.tracking.course_error) for d in tail),
        "altitude_m": error_stats(d.tracking.altitude_error for d in tracked),
        "bank_cmd_deg": max(abs(degrees(c.bank)) for c in commands),
        "bank_actual_deg": max(abs(degrees(s.state.bank)) for s in snapshots),
        "settled_bank_deg": fmean(degrees(d.tracking.snapshot.state.bank) for d in tail) if tail else None,
        "bank_rate_deg_s": max(abs(degrees(s.state.bank_rate)) for s in snapshots),
        "flight_path_deg": max(abs(degrees(s.state.flight_path_angle)) for s in snapshots),
        "pitch_rate_deg_s": max(abs(degrees(s.body_pitch_rate)) for s in snapshots),
        "min_speed_mps": min(s.state.airspeed for s in snapshots),
        "min_stall_ratio": min(s.stall_ratio for s in snapshots),
        "load_range": [min(s.effective_load for s in snapshots), max(s.effective_load for s in snapshots)],
        "model_limits": sorted({flag for s in snapshots for flag in s.limitations}),
        "guidance_limits": sorted({flag for d in tracked for flag in d.tracking.command_limits}),
    }


def _chart(filename, title, panels, *, equal_axes=False):
    """Write compact SVG plots with uniform plan aspect or shared time panels."""
    width, panel_height = 850, 395 if equal_axes else 230
    height = 70 + panel_height * len(panels)
    svg = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" '
        f'viewBox="0 0 {width} {height}" role="img">',
        f'<title>{title}</title><rect width="{width}" height="{height}" fill="#fbfaf7"/>',
        '<g fill="#213641" font-family="system-ui, sans-serif">',
        f'<text x="28" y="31" font-size="21" font-weight="650">{title}</text>',
        '<text x="28" y="51" font-size="12">Standalone FW-A1 numerical simulation · calm air</text>',
    ]
    colors = ("#405666", "#cb542d")
    for i, (xlabel, ylabel, curves) in enumerate(panels):
        left, top = 74, 88 + i * panel_height
        plot_width, plot_height = 738, 320 if equal_axes else 155
        points = [point for _, series in curves for point in series]
        xmin, xmax = min(x for x, _ in points), max(x for x, _ in points)
        ymin, ymax = min(y for _, y in points), max(y for _, y in points)
        xmid, ymid = (xmin + xmax) / 2, (ymin + ymax) / 2
        xspan, yspan = 1.12 * max(xmax - xmin, 1), 1.15 * max(ymax - ymin, 1)
        if equal_axes:
            scale = min(plot_width / xspan, plot_height / yspan)
            xspan, yspan = plot_width / scale, plot_height / scale
        if equal_axes:
            xmin = xmid - xspan / 2
        else:
            xspan = max(xmax - xmin, 1e-9)
        ymin = ymid - yspan / 2

        svg.append(f'<rect x="{left}" y="{top}" width="{plot_width}" height="{plot_height}" '
                   'fill="white" stroke="#d8e0e2"/>')
        for tick in range(5):
            fraction = tick / 4
            x = left + fraction * plot_width
            y = top + plot_height - fraction * plot_height
            svg.append(f'<path d="M{x:.1f} {top} v{plot_height} M{left} {y:.1f} h{plot_width}" '
                       'stroke="#e8edef"/>')
            svg.append(f'<text x="{x:.1f}" y="{top+plot_height+16}" font-size="10" text-anchor="middle">'
                       f'{xmin + fraction*xspan:.1f}</text>')
            svg.append(f'<text x="{left-8}" y="{y+3:.1f}" font-size="10" text-anchor="end">'
                       f'{ymin + fraction*yspan:.1f}</text>')
        svg.append(f'<text x="{left}" y="{top-9}" font-size="12">{ylabel}</text>')
        svg.append(f'<text x="{left+plot_width/2}" y="{top+plot_height+32}" '
                   f'font-size="12" text-anchor="middle">{xlabel}</text>')
        for index, (label, series) in enumerate(curves):
            color = colors[index]
            coords = " ".join(
                f"{left + plot_width*(x-xmin)/xspan:.1f},"
                f"{top + plot_height*(1-(y-ymin)/yspan):.1f}" for x, y in series
            )
            dash = ' stroke-dasharray="4 4"' if index == 0 and len(curves) > 1 else ""
            svg.append(f'<polyline points="{coords}" stroke="{color}" fill="none" '
                       f'stroke-width="{2.3 if dash else 1.55}"{dash}/>')
            svg.append(f'<text x="{left+plot_width-115*(len(curves)-index)}" y="{top-9}" '
                       f'font-size="11" fill="{color}">{label}</text>')
    svg.append("</g></svg>")
    filename.write_text("\n".join(svg) + "\n", encoding="utf-8")


def _plots(output, name, plan, decisions):
    if name not in ("racetrack", "rectangle-20", "straight-left", "altitude"):
        return
    tracked = [decision for decision in decisions if decision.tracking is not None]
    interval = max(1, len(tracked) // 1000)
    rows = tracked[::interval]
    if rows[-1] is not tracked[-1]:
        rows = [*rows, tracked[-1]]
    if name != "altitude":
        length = plan.path.one_lap_length or plan.path.length
        reference = [plan.path.evaluate(i * length / 720).position[:2] for i in range(721)]
        actual = [row.progress.position[:2] for row in rows]
        title = {"racetrack": "Racetrack at 15 m/s", "rectangle-20": "Rounded rectangle at 20 m/s",
                 "straight-left": "Straight entry with lateral and course offsets"}[name]
        _chart(output / f"{name}.svg", title, [
            ("East (m)", "North (m)", [("Reference", reference), ("Aircraft", actual)]),
        ], equal_axes=True)
    if name == "rectangle-20":
        bank = [(r.progress.time_s, degrees(r.tracking.snapshot.state.bank)) for r in rows]
        commands = [(r.progress.time_s, degrees(r.command.bank)) for r in rows if r.command is not None]
        xte = [(r.progress.time_s, r.tracking.projection.cross_track) for r in rows]
        _chart(output / "turn-response.svg", "Rounded rectangle tracking at 20 m/s", [
            ("Simulation time (s)", "Signed cross-track (m)", [("Error", xte)]),
            ("Simulation time (s)", "Wind-axis bank (deg)", [("Commanded", commands), ("Realized", bank)]),
        ])
    if name == "altitude":
        expected = [(r.progress.time_s, r.tracking.projection.sample.altitude) for r in rows]
        actual = [(r.progress.time_s, r.progress.position[2]) for r in rows]
        _chart(output / "altitude.svg", "Level, climb, descent and level", [
            ("Simulation time (s)", "World altitude (m)", [("Reference", expected), ("Aircraft", actual)]),
        ])


def main():
    """Print deterministic fixture summaries and optionally generate diagnostics."""
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--plots", type=Path, help="write standalone numerical SVGs here")
    parser.add_argument("--traces", type=Path, help="optionally write all guidance ticks as JSON Lines")
    arguments = parser.parse_args()
    for directory in (arguments.plots, arguments.traces):
        if directory:
            directory.mkdir(parents=True, exist_ok=True)
    complete = True
    for fixture in fixtures():
        plan, decisions = simulate(fixture)
        print(fixture.name, json.dumps(summarize(plan, decisions), sort_keys=True), flush=True)
        complete = complete and decisions[-1].progress.status == "complete"
        if arguments.plots:
            _plots(arguments.plots, fixture.name, plan, decisions)
        if arguments.traces:
            with (arguments.traces / f"{fixture.name}.jsonl").open("w", encoding="utf-8") as stream:
                for decision in decisions:
                    stream.write(json.dumps(asdict(decision), allow_nan=False) + "\n")
    return 0 if complete else 1


if __name__ == "__main__":
    raise SystemExit(main())
