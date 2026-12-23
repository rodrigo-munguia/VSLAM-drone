"""Platform-independent horizontal arc-length geometry for V1 aerial missions."""

from __future__ import annotations

from bisect import bisect_right
from dataclasses import dataclass, field
from math import atan2, cos, dist, floor, hypot, isfinite, pi, radians, sin, tan, tau, ulp
from typing import Collection

from .mission_contract import Diagnostic, Frame, Item, Mission


XY = tuple[float, float]
ENU = tuple[float, float, float]
POSITION_TOL_M = 1e-8
TANGENT_TOL = 1e-8
REVERSAL_TOL_RAD = 1e-6


def _tolerance(*values: float) -> float:
    return max(POSITION_TOL_M, 8 * max(ulp(value) for value in values))


def _dot(a: XY, b: XY) -> float:
    return a[0] * b[0] + a[1] * b[1]


def _cross(a: XY, b: XY) -> float:
    return a[0] * b[1] - a[1] * b[0]


@dataclass(frozen=True)
class Reference:
    """Position, tangent, curvature and vertical gradient at one spatial point."""

    position: ENU
    tangent: XY
    curvature: float
    dz_ds: float

    @property
    def altitude(self) -> float:
        """Return reference Z in the authored vertical datum."""
        return self.position[2]


class GeometryError(ValueError):
    """A geometry failure associated with its authored field or item."""

    def __init__(self, diagnostic: Diagnostic):
        self.diagnostic = diagnostic
        super().__init__(f"{diagnostic.code} at {diagnostic.path}: {diagnostic.message}")


def _input_point(point, dimension):
    if len(point) != dimension or not all(isfinite(value) for value in point):
        raise ValueError(f"Expected a finite {dimension}-component point.")
    return tuple(point)


def _interval(lo, hi, length):
    if not (isfinite(lo) and isfinite(hi) and 0 <= lo <= hi <= length):
        raise ValueError("Progress bounds must be finite, ordered and within the path.")


def _height(start, end, fraction):
    return start + (end - start) * fraction


@dataclass(frozen=True)
class Line:
    """Straight segment with linearly interpolated altitude."""

    start: ENU
    end: ENU
    length: float = field(init=False)
    tangent: XY = field(init=False)
    dz_ds: float = field(init=False)

    def __post_init__(self):
        start = _input_point(self.start, 3)
        end = _input_point(self.end, 3)
        delta = (end[0] - start[0], end[1] - start[1])
        length = hypot(*delta)
        if not isfinite(length) or length <= _tolerance(*start[:2], *end[:2]):
            raise ValueError("Line requires a nondegenerate horizontal displacement.")
        grade = (end[2] - start[2]) / length
        if not isfinite(grade):
            raise ValueError("Line altitude gradient is not finite.")
        object.__setattr__(self, "start", start)
        object.__setattr__(self, "end", end)
        object.__setattr__(self, "length", length)
        object.__setattr__(self, "tangent", (delta[0] / length, delta[1] / length))
        object.__setattr__(self, "dz_ds", grade)

    def evaluate(self, s: float) -> Reference:
        """Evaluate within the inclusive local interval."""
        _interval(s, s, self.length)
        if s == self.length:
            position = self.end
        else:
            position = (self.start[0] + s * self.tangent[0], self.start[1] + s * self.tangent[1],
                        _height(self.start[2], self.end[2], s / self.length))
        return Reference(position, self.tangent, 0.0, self.dz_ds)

    def project(self, point: XY, *, bounds: tuple[float, float] | None = None) -> float:
        """Return the closest local progress in the requested inclusive interval."""
        point = _input_point(point, 2)
        lo, hi = (0.0, self.length) if bounds is None else bounds
        _interval(lo, hi, self.length)
        delta = (point[0] - self.start[0], point[1] - self.start[1])
        progress = _dot(delta, self.tangent)
        if not isfinite(progress):
            raise ValueError("Projection displacement exceeds the finite range.")
        return min(hi, max(lo, progress))


@dataclass(frozen=True)
class Arc:
    """Directed circular segment, including an internal full-turn orbit."""

    center: XY
    radius: float
    start_angle: float
    sweep: float
    start_z: float
    end_z: float
    length: float = field(init=False)
    dz_ds: float = field(init=False)

    def __post_init__(self):
        center = _input_point(self.center, 2)
        if (not all(isfinite(v) for v in
                    (self.radius, self.start_angle, self.sweep, self.start_z, self.end_z))
                or self.radius <= _tolerance(*center)
                or not 8 * ulp(tau) < abs(self.sweep) <= tau):
            raise ValueError("Arc requires finite coordinates, a resolvable radius and nonzero sweep.")
        length = self.radius * abs(self.sweep)
        if (not isfinite(length) or length <= POSITION_TOL_M
                or not all(isfinite(abs(c) + self.radius) for c in center)):
            raise ValueError("Arc extent or length is outside the resolvable range.")
        # A full revolution should close in all three coordinates.
        if abs(self.sweep) == tau and self.start_z != self.end_z:
            raise ValueError("A full-turn orbit requires constant altitude.")
        grade = (self.end_z - self.start_z) / length
        if not isfinite(grade):
            raise ValueError("Arc altitude gradient is not finite.")
        object.__setattr__(self, "center", center)
        object.__setattr__(self, "start_angle", self.start_angle % tau)
        object.__setattr__(self, "length", length)
        object.__setattr__(self, "dz_ds", grade)

    @property
    def direction(self) -> int:
        """Return +1 for CCW and -1 for CW."""
        return 1 if self.sweep > 0 else -1

    def evaluate(self, s: float) -> Reference:
        """Evaluate within the inclusive local interval."""
        _interval(s, s, self.length)
        fraction = s / self.length
        angle = self.start_angle if s == self.length and abs(self.sweep) == tau else (
            self.start_angle + self.sweep * fraction
        )
        east, north = cos(angle), sin(angle)
        position = (self.center[0] + self.radius * east, self.center[1] + self.radius * north,
                    self.end_z if s == self.length else _height(self.start_z, self.end_z, fraction))
        return Reference(position, (-self.direction * north, self.direction * east),
                         self.direction / self.radius, self.dz_ds)

    def project(self, point: XY, *, bounds: tuple[float, float] | None = None) -> float:
        """Project analytically using the radial candidate and interval endpoints."""
        point = _input_point(point, 2)
        lo, hi = (0.0, self.length) if bounds is None else bounds
        _interval(lo, hi, self.length)
        delta = (point[0] - self.center[0], point[1] - self.center[1])
        if not all(isfinite(value) for value in delta):
            raise ValueError("Projection displacement exceeds the finite range.")
        if hypot(*delta) <= _tolerance(*point, *self.center):
            return lo
        radial = ((self.direction * (atan2(delta[1], delta[0]) - self.start_angle))
                  % tau) * self.radius
        candidates = (lo, radial, hi) if lo < radial < hi else (lo, hi)
        distances = tuple(dist(point, self.evaluate(s).position[:2]) for s in candidates)
        nearest = min(distances)
        if not isfinite(nearest):
            raise ValueError("Projection distance exceeds the finite range.")
        tolerance = _tolerance(*point, *self.center, nearest)
        return next(s for s, distance in zip(candidates, distances)
                    if distance - nearest <= tolerance)


@dataclass(frozen=True)
class Segment:
    """Primitive and its mission provenance."""

    id: str
    source_item_id: str
    source_path: str
    geometry: Line | Arc
    from_item_id: str | None = None

    @property
    def length(self) -> float:
        """Return one traversal of the primitive in meters."""
        return self.geometry.length


@dataclass(frozen=True)
class Boundary:
    """Authored stop, fly-through marker or hover at an explicit point."""

    item_id: str
    source_path: str
    kind: str
    position: ENU
    seconds: float | None = None


@dataclass(frozen=True)
class VerticalAction:
    item_id: str
    source_path: str
    kind: str
    start: ENU
    end: ENU


@dataclass(frozen=True)
class Marker:
    """An authored fly-through boundary attached to an unwrapped path position."""

    s: float
    boundary: Boundary


def _offsets(lengths):
    values = [0.0]
    for length in lengths:
        end = values[-1] + length
        if not isfinite(end) or end <= values[-1]:
            raise ValueError("Cumulative path distance exceeds the resolvable range.")
        values.append(end)
    return tuple(values)


@dataclass(frozen=True)
class PathSection:
    """A moving section with a single stored copy of its ordered segments."""

    segments: tuple[Segment, ...]
    closed: bool
    laps: int
    offsets: tuple[float, ...] = field(init=False)
    length: float = field(init=False)

    def __post_init__(self):
        offsets = _offsets(segment.length for segment in self.segments)
        try:
            length = offsets[-1] * self.laps
        except OverflowError:
            raise ValueError("Lap count exceeds the resolvable traversal range.") from None
        # At least one primitive must remain resolvable at the final lap.
        smallest = min(segment.length for segment in self.segments)
        if not isfinite(length) or ulp(length) >= smallest:
            raise ValueError("Lap count exceeds the resolvable traversal range.")
        object.__setattr__(self, "offsets", offsets)
        object.__setattr__(self, "length", length)

    @property
    def one_lap_length(self) -> float:
        """Return the length of one copy of the section."""
        return self.offsets[-1]


@dataclass(frozen=True)
class PathSample(Reference):
    """Reference and location within a moving path and its repeated section."""

    segment_id: str
    source_item_id: str
    segment_s: float
    s: float
    wrapped_s: float
    total_length: float
    section_index: int
    lap_index: int


@dataclass(frozen=True)
class Projection:
    """Horizontal nearest point and left-positive signed cross-track error."""

    sample: PathSample
    cross_track: float
    distance: float


def _phase(s, period, base):
    quotient, relative = divmod(s - base, period)
    if not isfinite(quotient):
        raise ValueError("Progress exceeds the resolvable lap range.")
    lap = int(quotient)
    # A represented seam can fall just to either side of its mathematical
    # value. Match the same expression used to place it in the path.
    if s == base + (lap + 1) * period:
        return lap + 1, 0.0
    if s == base + lap * period:
        return lap, 0.0
    return lap, relative


@dataclass(frozen=True)
class Path:
    """Continuous moving block with optional repeats inside or around it."""

    sections: tuple[PathSection, ...]
    markers: tuple[Marker, ...] = ()
    offsets: tuple[float, ...] = field(init=False)

    def __post_init__(self):
        object.__setattr__(self, "offsets", _offsets(section.length for section in self.sections))

    @property
    def length(self) -> float:
        """Return the complete finite traversal length including repeats."""
        return self.offsets[-1]

    @property
    def closed(self) -> bool:
        """Whether this entire block is one authored circular or closed section."""
        return len(self.sections) == 1 and self.sections[0].closed

    @property
    def one_lap_length(self) -> float | None:
        """Return the period of a closed block, or None for an open block."""
        return self.sections[0].one_lap_length if self.closed else None

    @property
    def lap_count(self) -> int | None:
        """Return the authored finite laps of a closed block."""
        return self.sections[0].laps if self.closed else None

    @property
    def segments(self) -> tuple[Segment, ...]:
        """Return each stored segment once in traversal order."""
        return tuple(segment for section in self.sections for segment in section.segments)

    def _sample(self, section_index, index, local, s, lap):
        section = self.sections[section_index]
        segment = section.segments[index]
        ref = segment.geometry.evaluate(local)
        wrapped = section.offsets[index] + local if self.closed else s
        if self.closed and wrapped == section.one_lap_length:
            wrapped = 0.0
        return PathSample(ref.position, ref.tangent, ref.curvature, ref.dz_ds,
                          segment.id, segment.source_item_id, local, s, wrapped,
                          self.length, section_index, lap)

    def evaluate(self, s: float, *, wrap: bool = False) -> PathSample:
        """Evaluate unwrapped progress. Wrap optionally extends a closed path."""
        if wrap and not self.closed:
            raise ValueError("Wrapping requires a closed path.")
        if not isfinite(s):
            raise ValueError("Progress must be finite.")
        if not wrap:
            _interval(s, s, self.length)
        index = 0 if self.closed else min(bisect_right(self.offsets, s) - 1, len(self.sections) - 1)
        section = self.sections[index]
        base = self.offsets[index]
        if not wrap and s == self.offsets[index + 1]:
            last = len(section.segments) - 1
            return self._sample(index, last, section.segments[last].length, s, section.laps - 1)
        if wrap and ulp(s) >= min(segment.length for segment in section.segments):
            raise ValueError("Progress exceeds the resolvable lap range.")
        lap, phase = _phase(s, section.one_lap_length, base) if section.closed else (0, s - base)
        segment_index = min(bisect_right(section.offsets, phase) - 1, len(section.segments) - 1)
        # Repeated lap arithmetic can land just below an exactly authored join.
        next_index = segment_index + 1
        lap_start = lap * section.one_lap_length
        if (next_index < len(section.segments)
                and s == base + (lap_start + section.offsets[next_index])):
            segment_index = next_index
            phase = section.offsets[next_index]
        segment = section.segments[segment_index]
        segment_s = min(segment.length, phase - section.offsets[segment_index])
        return self._sample(index, segment_index, segment_s, s, lap)

    def lookahead(self, s: float, distance: float, *, wrap: bool = False) -> PathSample:
        """Look forward by nonnegative arc length, clamping at a finite end."""
        self.evaluate(s, wrap=wrap)
        if not isfinite(distance) or distance < 0:
            raise ValueError("Lookahead distance must be finite and nonnegative.")
        target = s + distance
        return self.evaluate(target if wrap else min(self.length, target), wrap=wrap)

    def project(
        self, point: XY, *, segment_ids: Collection[str] | None = None,
        bounds: tuple[float, float] | None = None, wrap: bool = False,
    ) -> Projection:
        """Project within a branch/interval. Ties favor earliest progress, then segment order."""
        point = _input_point(point, 2)
        lo, hi = (0.0, self.length) if bounds is None else bounds
        if wrap:
            if not self.closed or not (isfinite(lo) and isfinite(hi) and lo <= hi):
                raise ValueError("Wrapped projection requires a closed path and finite ordered bounds.")
        else:
            _interval(lo, hi, self.length)

        best = None
        for section_index, section in enumerate(self.sections):
            base = self.offsets[section_index]
            clip_lo, clip_hi = (lo, hi) if wrap else (max(lo, base), min(hi, self.offsets[section_index + 1]))
            if clip_lo > clip_hi:
                continue
            for index, segment in enumerate(section.segments):
                if segment_ids is not None and segment.id not in segment_ids:
                    continue
                for lap, start, local_lo, local_hi in _projection_windows(
                    section, index, base, clip_lo, clip_hi, wrap
                ):
                    local = segment.geometry.project(point, bounds=(local_lo, local_hi))
                    s = min(clip_hi, max(clip_lo, start + local))
                    sample = self._sample(section_index, index, local, s, lap)
                    ref = sample.position
                    distance = dist(point, ref[:2])
                    delta = (point[0] - ref[0], point[1] - ref[1])
                    cross_track = _cross(sample.tangent, delta)
                    if not isfinite(distance) or not isfinite(cross_track):
                        raise ValueError("Projection distance exceeds the finite range.")
                    tolerance = _tolerance(*point, *ref[:2], distance)
                    if (best is None or best.distance - distance > tolerance
                            or (abs(best.distance - distance) <= tolerance and s < best.sample.s)):
                        best = Projection(sample, cross_track, distance)
        if best is None:
            raise ValueError("No permitted segment intersects the projection interval.")
        return best


def _projection_windows(section, index, base, lo, hi, wrap):
    """Yield the first overlapping visit and the next, which is full or last."""
    period = section.one_lap_length
    first_start = base + section.offsets[index]
    segment_length = section.segments[index].length
    if section.closed:
        ratio = (lo - first_start) / period
        if not isfinite(ratio) or max(ulp(lo), ulp(hi)) >= segment_length:
            raise ValueError("Projection window exceeds the resolvable lap range.")
        first_lap = floor(ratio)
        # Include the preceding visit at a closed interval's shared endpoint.
        visits = range(first_lap - 1, first_lap + 3)
    else:
        visits = (0,)
    for lap in visits:
        if not wrap and not 0 <= lap < section.laps:
            continue
        start = base + (lap * period + section.offsets[index])
        end = base + (lap * period + section.offsets[index + 1])
        if start <= hi and lo <= end:
            local_lo = min(segment_length, max(0.0, lo - start))
            local_hi = segment_length if end <= hi else min(segment_length, hi - start)
            if local_lo <= local_hi:
                yield lap, start, local_lo, local_hi


@dataclass(frozen=True)
class CompiledMission:
    """Reference geometry and action boundaries with unchanged registration."""

    id: str
    frame: Frame
    entries: tuple[Path | Boundary | VerticalAction, ...]

    @property
    def paths(self) -> tuple[Path, ...]:
        """Return moving blocks in their authored order."""
        return tuple(entry for entry in self.entries if isinstance(entry, Path))


def _error(code, path, message, item_id):
    raise GeometryError(Diagnostic(code, path, message, item_id))


def _primitive(factory, args, item_id, path, *, identifier=None, from_item_id=None):
    try:
        geometry = factory(*args)
    except ValueError as error:
        code = "degenerate_line" if factory is Line else "invalid_arc"
        _error(code, path, str(error), item_id)
    return Segment(identifier or path, item_id, path, geometry, from_item_id)


def _start(segment):
    return segment.geometry.evaluate(0.0)


def _end(segment):
    return segment.geometry.evaluate(segment.length)


def _same_position(a, b, item_id, path, *, seam=False):
    if dist(a[:2], b[:2]) > _tolerance(*a[:2], *b[:2]):
        _error("invalid_closed_seam" if seam else "disconnected_segments", path,
               "Horizontal endpoints do not coincide.", item_id)
    if abs(a[2] - b[2]) > _tolerance(a[2], b[2]):
        _error("altitude_discontinuity", path, "Endpoint altitudes do not coincide.", item_id)


def _join(left, right, *, seam=False, source=None):
    a, b = _end(left), _start(right)
    item_id, path = source or (right.source_item_id, right.source_path)
    _same_position(a.position, b.position, item_id, path, seam=seam)
    if dist(a.tangent, b.tangent) > TANGENT_TOL:
        _error("invalid_closed_seam" if seam else "non_tangent_join", path,
               "Continuous motion requires matching directed tangents.", item_id)


def _section(segments, closed, laps, item_id, path):
    for left, right in zip(segments, segments[1:]):
        _join(left, right)
    if closed:
        _join(segments[-1], segments[0], seam=True, source=(item_id, path))
    try:
        return PathSection(tuple(segments), closed, laps)
    except ValueError as error:
        _error("invalid_path_length", path, str(error), item_id)


def _explicit(item: Item, path: str) -> Segment:
    p = item.parameter
    if item.type == "line":
        return _primitive(Line, (p("from"), p("to")), item.id, path)
    if item.type == "arc":
        return _primitive(Arc, (p("center_xy"), p("radius_m"), radians(p("start_deg") % 360.0),
                                radians(p("sweep_deg")), *p("z_m")), item.id, path)
    sweep = tau if p("direction") == "ccw" else -tau
    return _primitive(Arc, (p("center_xy"), p("radius_m"), radians(p("start_deg") % 360.0),
                            sweep, p("z_m"), p("z_m")), item.id, path)


def _rounded(item: Item, path: str) -> PathSection:
    p = item.parameter
    vertices = p("vertices")
    count = len(vertices)
    closed = p("closed")
    radius = p("radius_m")
    altitude = vertices[0][2]
    for index, vertex in enumerate(vertices):
        if vertex[2] != altitude:
            _error("rounded_altitude_unsupported", f"{path}.vertices[{index}][2]",
                   "Use constant vertex altitude or author explicit line/arc elevations.", item.id)

    leg_count = count if closed else count - 1
    legs = []
    for index in range(leg_count):
        end_index = (index + 1) % count
        leg_path = f"{path}.vertices[{end_index}]"
        leg = _primitive(Line, (vertices[index], vertices[end_index]), item.id, leg_path)
        legs.append(leg.geometry)

    entries = list(vertices)
    exits = list(vertices)
    trims = [0.0] * count
    fillets = {}
    for index in range(count) if closed else range(1, count - 1):
        incoming = legs[index - 1].tangent
        outgoing = legs[index].tangent
        angle = atan2(_cross(incoming, outgoing), _dot(incoming, outgoing))
        vertex_path = f"{path}.vertices[{index}]"
        if abs(angle) <= TANGENT_TOL:
            continue
        if pi - abs(angle) <= REVERSAL_TOL_RAD:
            _error("near_reversal", vertex_path,
                   "A near-reversal needs an explicit turn or a stop boundary.", item.id)
        trims[index] = radius * tan(abs(angle) / 2)
        east, north, _ = vertices[index]
        entry = (east - trims[index] * incoming[0], north - trims[index] * incoming[1], altitude)
        exit = (east + trims[index] * outgoing[0], north + trims[index] * outgoing[1], altitude)
        entries[index], exits[index] = entry, exit
        sign = 1 if angle > 0 else -1
        normal = (-sign * incoming[1], sign * incoming[0])
        center = (entry[0] + radius * normal[0], entry[1] + radius * normal[1])
        start = atan2(-normal[1], -normal[0])
        fillets[index] = (center, radius, start, angle, altitude, altitude)

    segments = []
    for index, leg in enumerate(legs):
        next_index = (index + 1) % count
        available = leg.length - (trims[index] + trims[next_index])
        start, end = exits[index], entries[next_index]
        tolerance = _tolerance(*vertices[index][:2], *vertices[next_index][:2], leg.length)
        if not isfinite(available) or available < -tolerance:
            _error("insufficient_fillet_space", f"{path}.vertices[{next_index}]",
                   f"Trims on leg {index} exceed its available horizontal length.", item.id)
        if available > tolerance:
            segments.append(_primitive(Line, (start, end), item.id, f"{path}.vertices[{next_index}]",
                                       identifier=f"{path}.generated_line[{index}]"))
        if next_index in fillets:
            fillet = _primitive(Arc, fillets[next_index], item.id, f"{path}.vertices[{next_index}]",
                                identifier=f"{path}.generated_arc[{next_index}]")
            _same_position(_start(fillet).position, entries[next_index], item.id, fillet.source_path)
            _same_position(_end(fillet).position, exits[next_index], item.id, fillet.source_path)
            segments.append(fillet)
    return _section(segments, closed, p("laps"), item.id, path)


def _compile_section(item: Item, path: str) -> PathSection:
    if item.type in ("line", "arc", "orbit"):
        orbit = item.type == "orbit"
        return _section((_explicit(item, path),), orbit, item.parameter("laps") if orbit else 1,
                        item.id, path)
    if item.type == "circuit":
        segments = tuple(_explicit(segment, f"{path}.segments[{index}]")
                         for index, segment in enumerate(item.segments))
        return _section(segments, True, item.parameter("laps"), item.id, path)
    if item.type == "rounded_waypoints":
        return _rounded(item, path)
    _error("unsupported_geometry", f"{path}.type",
           f"Geometric compilation is not available for {item.type!r}.", item.id)


def compile_mission(mission: Mission) -> CompiledMission:
    """Compile a structurally loaded mission, independently of execution profiles."""
    entries = []
    sections = []
    markers = []
    length = 0.0
    anchor = None

    def append(section):
        nonlocal length, anchor
        first = section.segments[0]
        if sections:
            _join(sections[-1].segments[-1], first)
        if anchor is not None:
            _same_position(anchor.position, _start(first).position, anchor.item_id, anchor.source_path)
        end = length + section.length
        if (not isfinite(end) or end <= length
                or ulp(end) >= min(segment.length for segment in section.segments)):
            _error("invalid_path_length", first.source_path,
                   "Cumulative path distance exceeds the resolvable range.", first.source_item_id)
        sections.append(section)
        length = end
        anchor = None

    def flush():
        nonlocal length
        if sections:
            entries.append(Path(tuple(sections), tuple(markers)))
        else:
            entries.extend(marker.boundary for marker in markers)
        sections.clear()
        markers.clear()
        length = 0.0

    vertical = [item.type for item in mission.items
                if item.type in ("vertical_takeoff", "vertical_land")]
    if vertical and (vertical != ["vertical_takeoff", "vertical_land"]
                     or mission.items[0].type != "vertical_takeoff"
                     or mission.items[-1].type != "vertical_land"):
        _error("vertical_action_order", "$.items", "Full flight requires initial takeoff and final landing.", None)

    previous = None
    for index, item in enumerate(mission.items):
        path = f"$.items[{index}]"
        if item.type in ("vertical_takeoff", "vertical_land"):
            start, end = item.parameter("from"), item.parameter("to")
            takeoff = item.type == "vertical_takeoff"
            if start[:2] != end[:2] or (end[2] <= start[2] if takeoff else end[2] >= start[2]):
                _error("vertical_action_geometry", path, "Use one XY and the correct vertical direction.", item.id)
            if takeoff:
                anchor = Boundary(item.id, path, item.type, end)
            else:
                previous_position = _end(sections[-1].segments[-1]) if sections else (
                    anchor.position if anchor else None)
                if previous_position is None or not any(isinstance(entry, Path) for entry in entries) and not sections:
                    _error("vertical_action_order", path, "Landing requires an airborne moving block.", item.id)
                _same_position(previous_position, start, item.id, path)
                flush()
            entries.append(VerticalAction(item.id, path, item.type, start, end))
        elif item.type in ("waypoint", "hover"):
            if item.type == "hover":
                boundary = Boundary(item.id, path, "hover", item.parameter("at"), item.parameter("seconds"))
            else:
                boundary = Boundary(item.id, path, item.parameter("arrival"), item.parameter("enu"))
                if previous is not None and previous.type == "waypoint":
                    segment = _primitive(Line, (previous.parameter("enu"), boundary.position),
                                         item.id, path, identifier=f"{path}.incoming",
                                         from_item_id=previous.id)
                    append(_section((segment,), False, 1, item.id, path))

            if sections:
                end = _end(sections[-1].segments[-1]).position
                _same_position(end, boundary.position, item.id, path)
            elif anchor is not None:
                _same_position(anchor.position, boundary.position, item.id, path)
            if boundary.kind == "fly_through":
                markers.append(Marker(length, boundary))
            else:
                flush()
                entries.append(boundary)
            anchor = boundary
        else:
            append(_compile_section(item, path))
        previous = item
    flush()
    return CompiledMission(mission.id, mission.frame, tuple(entries))
