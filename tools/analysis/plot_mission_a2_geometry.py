#!/usr/bin/env python3
"""Render four MISSION-A2 geometric diagnostics as dependency-free SVGs."""

from html import escape
from math import ceil, floor, pi
from pathlib import Path

from webot_package.mission_contract import Frame, Item, Mission, load_mission
from webot_package.mission_geometry import Arc, compile_mission


ROOT = Path(__file__).resolve().parents[2]
EXAMPLES = ROOT / "docs" / "contracts" / "examples"
OUTPUT = ROOT / "docs" / "vslam-mission-a2"


def _example(name):
    mission = load_mission(EXAMPLES / f"{name}.mission.json")
    loop = mission.items[0]
    authored = loop.parameter("vertices") if loop.type == "rounded_waypoints" else tuple(
        segment.parameter(endpoint) for segment in loop.segments if segment.type == "line"
        for endpoint in ("from", "to")
    )
    return compile_mission(mission).paths[0], authored


def _open_route(vertices, radius):
    item = Item("bend", "rounded_waypoints", (
        ("closed", False), ("laps", 1), ("radius_m", radius), ("vertices", vertices),
    ))
    mission = Mission(1, "example", Frame("test-enu", "world_up"), (item,))
    return compile_mission(mission).paths[0], vertices


def _svg(title, path, authored, *, crossing=False):
    segments = path.segments
    samples = [segment.geometry.evaluate(segment.length * i / 32).position
               for segment in segments for i in range(33)]
    points = [*samples, *authored]
    xmin, xmax = min(p[0] for p in points), max(p[0] for p in points)
    ymin, ymax = min(p[1] for p in points), max(p[1] for p in points)
    scale = min(555 / max(xmax - xmin, 1), 295 / max(ymax - ymin, 1))
    gx, gy = 352, 245

    def xy(position):
        return (gx + (position[0] - (xmin + xmax) / 2) * scale,
                gy - (position[1] - (ymin + ymax) / 2) * scale)

    def coords(position):
        x, y = xy(position)
        return f"{x:.2f} {y:.2f}"

    svg = [
        '<svg xmlns="http://www.w3.org/2000/svg" width="940" height="500" viewBox="0 0 940 500" role="img">',
        f"<title>{escape(title)}</title>",
        '<rect width="940" height="500" fill="#fafaf8"/>',
        '<defs><marker id="direction" markerWidth="8" markerHeight="8" refX="6" refY="4" orient="auto">',
        '<path d="M0 0 L7 4 L0 8 Z" fill="#243748"/></marker></defs>',
        '<g font-family="system-ui, sans-serif" fill="#243748">',
        f'<text x="34" y="39" font-size="23" font-weight="650">{escape(title)}</text>',
        '<rect x="36" y="66" width="632" height="363" fill="#fff" stroke="#dce3e6"/>',
        '<clipPath id="map"><rect x="37" y="67" width="630" height="361"/></clipPath>',
    ]

    grid = 50 if max(xmax - xmin, ymax - ymin) > 120 else 10
    svg.append('<g stroke="#e8edef" clip-path="url(#map)">')
    for east in range(floor(xmin / grid) * grid, ceil(xmax / grid) * grid + 1, grid):
        x, _ = xy((east, ymin))
        svg.append(f'<path d="M{x:.2f} 66 V429"/>')
    for north in range(floor(ymin / grid) * grid, ceil(ymax / grid) * grid + 1, grid):
        _, y = xy((xmin, north))
        svg.append(f'<path d="M36 {y:.2f} H668"/>')
    svg.append('</g>')

    if len(authored) > 2:
        trace = (*authored, authored[0]) if path.closed else authored
        svg.append('<polyline fill="none" stroke="#a6aeb4" stroke-dasharray="5 5" points="'
                   + " ".join(coords(p).replace(" ", ",") for p in trace) + '"/>')

    for index, segment in enumerate(segments, 1):
        primitive = segment.geometry
        start = primitive.evaluate(0).position
        end = primitive.evaluate(segment.length).position
        command = f"L {coords(end)}"
        color = "#15768a"
        if isinstance(primitive, Arc):
            radius = primitive.radius * scale
            command = (f"A {radius:.4f} {radius:.4f} 0 {int(abs(primitive.sweep) > pi)} "
                       f"{int(primitive.sweep < 0)} {coords(end)}")
            color = "#ca6032"
        svg.append(f'<path d="M {coords(start)} {command}" fill="none" stroke="{color}" stroke-width="3">'
                   f'<title>{escape(segment.id)} · {escape(segment.source_item_id)}</title></path>')
        # Put a short tangent arrow and its legend index beside each segment.
        point = primitive.evaluate(segment.length * 0.55)
        x, y = xy(point.position)
        dx, dy = point.tangent[0], -point.tangent[1]
        svg.append(f'<path d="M{x-7*dx:.2f} {y-7*dy:.2f} L{x+7*dx:.2f} {y+7*dy:.2f}" '
                   'stroke="#243748" stroke-width="1.4" marker-end="url(#direction)"/>')
        svg.append(f'<text x="{x-14*dy:.2f}" y="{y+14*dx+4:.2f}" text-anchor="middle" '
                   f'font-size="12" paint-order="stroke" stroke="white" stroke-width="3">{index}</text>')
        if index < len(segments) or path.closed:
            x, y = xy(end)
            svg.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="3.2" fill="white" stroke="#243748"/>')
        name = segment.id.rsplit(".", 1)[-1]
        if name.startswith("segments["):
            name = segment.source_item_id
        kind = "arc" if isinstance(primitive, Arc) else "line"
        y = 103 + index * 22
        svg.append(f'<text x="702" y="{y}" font-size="12"><tspan fill="{color}">{index} · {kind}</tspan>'
                   f'  {escape(name)}</text>')

    for position in authored:
        x, y = xy(position)
        svg.append(f'<path d="M{x-4:.2f} {y-4:.2f} l8 8 m-8 0 l8 -8" stroke="#828c94"/>')
    x, y = xy(path.evaluate(0).position)
    svg.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="6" fill="#fff" stroke="#1d393f" stroke-width="2"/>')
    svg.append(f'<text x="{x+10:.2f}" y="{y-10:.2f}" font-size="12" stroke="white" stroke-width="3" '
               f'paint-order="stroke">{"Entry seam" if path.closed else "Entry"}</text>')
    svg.append('<text x="702" y="101" font-size="13" font-weight="650">Segments in traversal order</text>')

    if crossing:
        query = (3, -2)
        selected = path.project(query, segment_ids={segments[0].id})
        free = path.project(query)
        free_index = next(i for i, segment in enumerate(segments, 1)
                          if segment.id == free.sample.segment_id)
        x1, y1 = xy(query)
        x2, y2 = xy(selected.sample.position)
        svg.append(f'<path d="M{x1:.2f} {y1:.2f} L{x2:.2f} {y2:.2f}" stroke="#9b326d" '
                   'stroke-width="2" stroke-dasharray="3 3"/>')
        svg.append(f'<circle cx="{x1:.2f}" cy="{y1:.2f}" r="5" fill="#9b326d"/>')
        svg.append(f'<circle cx="{x2:.2f}" cy="{y2:.2f}" r="5" fill="white" stroke="#9b326d" stroke-width="2"/>')
        svg.append(f'<text x="{x1+12:.2f}" y="{y1+15:.2f}" font-size="12" fill="#9b326d">Query</text>')
        for index, label in enumerate(("Projection on segment 1",
                                       f"Bounded s = {selected.sample.s:.2f} m",
                                       f"Signed cross-track = {selected.cross_track:.2f} m",
                                       f"Global s = {free.sample.s:.2f} m (segment {free_index})")):
            svg.append(f'<text x="702" y="{265 + 19 * index}" font-size="12" fill="#9b326d">{label}</text>')

    svg.extend((
        f'<text x="36" y="452" font-size="13">Local ENU plan view · east right, north up · grid {grid} m</text>',
        '<text x="36" y="473" font-size="12" fill="#62737f">× authored vertex · ○ segment join · '
        'arrows show traversal direction</text>',
        '</g></svg>',
    ))
    return "\n".join(svg) + "\n"


def main():
    """Write the canonical and diagnostic SVG fixtures."""
    OUTPUT.mkdir(exist_ok=True)
    rectangle, rect_vertices = _example("earth-rectangle")
    race, race_vertices = _example("earth-racetrack")
    rounded, rounded_vertices = _open_route(((-18, -6, 60), (-4, -6, 60), (8, 3, 60), (22, 3, 60)), 4)
    cross, cross_vertices = _open_route(((-30, -20, 60), (30, 20, 60), (-30, 20, 60), (30, -20, 60)), 7)
    for name, title, path, vertices in (
        ("rounded-rectangle", "Rounded rectangle", rectangle, rect_vertices),
        ("explicit-racetrack", "Explicit line-and-arc racetrack", race, race_vertices),
        ("open-rounded-route", "Open rounded route", rounded, rounded_vertices),
        ("crossing-projection", "Branch-aware projection at a crossing", cross, cross_vertices),
    ):
        (OUTPUT / f"{name}.svg").write_text(_svg(title, path, vertices, crossing=path is cross),
                                           encoding="utf-8")


if __name__ == "__main__":
    main()
