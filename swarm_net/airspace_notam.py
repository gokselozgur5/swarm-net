"""Dynamic NOTAM and time-windowed TFR geofence with reroute advisories."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math

Point3D = tuple[float, float, float]


class TfrSeverity(str, Enum):
    """Operational severity of a temporary flight restriction."""
    ADVISORY = "advisory"
    RESTRICTED = "restricted"
    PROHIBITED = "prohibited"


class RerouteAction(str, Enum):
    """Recommended tactical action when planning across active NOTAMs."""
    CLEAR = "clear"
    DETOUR_LATERAL = "detour_lateral"
    CLIMB_ABOVE = "climb_above"
    HOLD_FOR_EXPIRY = "hold_for_expiry"
    ABORT_BLOCKED = "abort_blocked"


def _validate_point(point: Point3D, label: str) -> None:
    if len(point) != 3 or not all(math.isfinite(c) for c in point):
        raise ValueError(f"{label} must contain 3 finite coordinates")


def _require_finite_margin(margin_m: float) -> None:
    if not math.isfinite(margin_m):
        raise ValueError("margin_m must be finite")


@dataclass(frozen=True)
class NotamWindow:
    """Half-open mission time window [start_s, end_s) for a NOTAM."""
    start_s: float
    end_s: float

    def __post_init__(self) -> None:
        if not (math.isfinite(self.start_s) and math.isfinite(self.end_s)) or self.end_s <= self.start_s:
            raise ValueError("NotamWindow requires finite bounds with end_s > start_s")

    def is_active(self, t_s: float) -> bool:
        """Return True if timestamp t_s falls within [start_s, end_s)."""
        return math.isfinite(t_s) and self.start_s <= t_s < self.end_s

    def overlaps(self, t_start: float, t_end: float) -> bool:
        """Return True if [t_start, t_end] intersects this window."""
        return self.start_s < t_end and t_start < self.end_s


def _clip_axis(v0: float, dv: float, lo: float, hi: float, t_lo: float, t_hi: float) -> tuple[float, float] | None:
    if 0.0 < abs(dv) <= 1e-12 and not (lo <= v0 <= hi):
        raise ValueError("axis span must exceed 1e-12")
    if abs(dv) <= 1e-12:
        return (t_lo, t_hi) if lo <= v0 <= hi else None
    a, b = (lo - v0) / dv, (hi - v0) / dv
    n_lo, n_hi = max(t_lo, min(a, b)), min(t_hi, max(a, b))
    return (n_lo, n_hi) if n_lo <= n_hi else None


@dataclass(frozen=True)
class TfrCylinder:
    """Vertical 3D cylindrical TFR volume."""
    center_x: float
    center_y: float
    radius_m: float
    min_z_m: float = 0.0
    max_z_m: float = float("inf")

    def __post_init__(self) -> None:
        if not (math.isfinite(self.center_x) and math.isfinite(self.center_y) and math.isfinite(self.radius_m)):
            raise ValueError("TfrCylinder center and radius must be finite")
        if not (self.radius_m > 0.0 and math.isfinite(self.min_z_m) and self.min_z_m <= self.max_z_m):
            raise ValueError("TfrCylinder requires radius_m > 0 and min_z_m <= max_z_m")

    def center_xy(self) -> tuple[float, float]:
        return (self.center_x, self.center_y)

    def top_clearance_z(self, margin_m: float) -> float | None:
        return self.max_z_m + margin_m if math.isfinite(self.max_z_m) else None

    def contains(self, point: Point3D, margin_m: float = 0.0) -> bool:
        """Return True if point lies inside cylinder expanded by margin_m."""
        _validate_point(point, "point")
        _require_finite_margin(margin_m)
        in_z = self.min_z_m - margin_m <= point[2] <= self.max_z_m + margin_m
        return in_z and math.hypot(point[0] - self.center_x, point[1] - self.center_y) <= self.radius_m + margin_m

    def intersects_segment(self, p0: Point3D, p1: Point3D, margin_m: float = 0.0) -> bool:
        """Return True if 3D segment [p0, p1] intersects cylinder plus margin_m."""
        _validate_point(p0, "p0")
        _validate_point(p1, "p1")
        _require_finite_margin(margin_m)
        clipped = _clip_axis(p0[2], p1[2] - p0[2], self.min_z_m - margin_m, self.max_z_m + margin_m, 0.0, 1.0)
        if clipped is None:
            return False
        t_lo, t_hi = clipped
        dx, dy = p1[0] - p0[0], p1[1] - p0[1]
        ax, ay, sx, sy = p0[0] + t_lo * dx, p0[1] + t_lo * dy, (t_hi - t_lo) * dx, (t_hi - t_lo) * dy
        ss = sx * sx + sy * sy
        if 0.0 < ss <= 1e-12:
            raise ValueError("clipped span squared must exceed 1e-12")
        u = 0.0 if ss <= 1e-12 else max(0.0, min(1.0, ((self.center_x - ax) * sx + (self.center_y - ay) * sy) / ss))
        return math.hypot(ax + u * sx - self.center_x, ay + u * sy - self.center_y) <= self.radius_m + margin_m


@dataclass(frozen=True)
class TfrBox:
    """Axis-aligned 3D bounding-box TFR volume."""
    min_corner: Point3D
    max_corner: Point3D

    def __post_init__(self) -> None:
        _validate_point(self.min_corner, "min_corner")
        if len(self.max_corner) != 3 or not all(math.isfinite(self.max_corner[i]) for i in (0, 1)):
            raise ValueError("max_corner X/Y must be finite")
        if math.isnan(self.max_corner[2]) or self.max_corner[2] == float("-inf"):
            raise ValueError("max_corner Z must be finite or +inf")
        if any(self.max_corner[i] < self.min_corner[i] for i in range(3)):
            raise ValueError("TfrBox requires max_corner >= min_corner on all axes")

    def center_xy(self) -> tuple[float, float]:
        return ((self.min_corner[0] + self.max_corner[0]) * 0.5, (self.min_corner[1] + self.max_corner[1]) * 0.5)

    def top_clearance_z(self, margin_m: float) -> float | None:
        return self.max_corner[2] + margin_m if math.isfinite(self.max_corner[2]) else None

    def contains(self, point: Point3D, margin_m: float = 0.0) -> bool:
        """Return True if point lies inside box expanded by margin_m."""
        _validate_point(point, "point")
        _require_finite_margin(margin_m)
        return all(self.min_corner[i] - margin_m <= point[i] <= self.max_corner[i] + margin_m for i in range(3))

    def intersects_segment(self, p0: Point3D, p1: Point3D, margin_m: float = 0.0) -> bool:
        """Return True if 3D segment [p0, p1] intersects box plus margin_m."""
        _validate_point(p0, "p0")
        _validate_point(p1, "p1")
        _require_finite_margin(margin_m)
        t_lo, t_hi = 0.0, 1.0
        for i in range(3):
            clipped = _clip_axis(p0[i], p1[i] - p0[i], self.min_corner[i] - margin_m, self.max_corner[i] + margin_m, t_lo, t_hi)
            if clipped is None:
                return False
            t_lo, t_hi = clipped
        return True


TfrGeometry = TfrCylinder | TfrBox


@dataclass(frozen=True)
class NotamZone:
    """Time-windowed NOTAM entry binding 3D geometry and severity."""
    notam_id: str
    geometry: TfrGeometry
    window: NotamWindow
    severity: TfrSeverity = TfrSeverity.RESTRICTED
    reason: str = ""

    def __post_init__(self) -> None:
        if not self.notam_id or not self.notam_id.strip():
            raise ValueError("notam_id must be a non-empty string")


@dataclass(frozen=True)
class TfrViolation:
    """Active TFR violation detail for a queried point or segment."""
    notam_id: str
    severity: TfrSeverity
    reason: str
    expires_in_s: float


@dataclass(frozen=True)
class RerouteAdvisory:
    """Reroute or hold advisory produced when evaluating a flight segment."""
    action: RerouteAction
    blocked_by: tuple[str, ...]
    waypoints: tuple[Point3D, ...]
    earliest_clear_s: float | None = None


class NotamAirspaceGuard:
    """Manages time-windowed NOTAM geofences, checks, and reroute advisories."""

    def __init__(self, safety_margin_m: float = 5.0) -> None:
        if not math.isfinite(safety_margin_m) or safety_margin_m < 0.0:
            raise ValueError("safety_margin_m must be finite and >= 0")
        self.safety_margin_m = safety_margin_m
        self._zones: dict[str, NotamZone] = {}

    def add_notam(self, zone: NotamZone) -> None:
        """Register or replace a time-windowed NOTAM zone."""
        self._zones[zone.notam_id] = zone

    def remove_notam(self, notam_id: str) -> bool:
        """Remove a NOTAM zone by ID; return True if it existed."""
        return self._zones.pop(notam_id, None) is not None

    def active_notams(self, t_s: float) -> list[NotamZone]:
        """Return active NOTAM zones at timestamp t_s, sorted by ID."""
        if not math.isfinite(t_s):
            raise ValueError("t_s must be finite")
        return [z for z in sorted(self._zones.values(), key=lambda n: n.notam_id) if z.window.is_active(t_s)]

    def prune_expired(self, t_s: float) -> int:
        """Remove NOTAMs with end_s <= t_s; return count removed."""
        if not math.isfinite(t_s):
            raise ValueError("t_s must be finite")
        expired = [nid for nid, z in self._zones.items() if z.window.end_s <= t_s]
        for nid in expired:
            del self._zones[nid]
        return len(expired)

    def _notams_in_span(self, t_start: float, t_end: float | None) -> list[NotamZone]:
        if t_end is None:
            return self.active_notams(t_start)
        if not (math.isfinite(t_start) and math.isfinite(t_end)) or t_end < t_start:
            raise ValueError("t_end must be finite and >= t_start")
        if t_end == t_start:
            return self.active_notams(t_start)
        return [z for z in sorted(self._zones.values(), key=lambda n: n.notam_id) if z.window.overlaps(t_start, t_end)]

    def check_point(self, point: Point3D, t_s: float) -> list[TfrViolation]:
        """Return active TFR violations containing point at timestamp t_s."""
        _validate_point(point, "point")
        return [
            TfrViolation(z.notam_id, z.severity, z.reason, z.window.end_s - t_s)
            for z in self.active_notams(t_s)
            if z.geometry.contains(point, self.safety_margin_m)
        ]

    def check_segment(self, p0: Point3D, p1: Point3D, t_start: float, t_end: float | None = None) -> list[TfrViolation]:
        """Return TFR violations intersected by segment [p0, p1] during [t_start, t_end]."""
        _validate_point(p0, "p0")
        _validate_point(p1, "p1")
        return [
            TfrViolation(z.notam_id, z.severity, z.reason, max(0.0, z.window.end_s - t_start))
            for z in self._notams_in_span(t_start, t_end)
            if z.geometry.intersects_segment(p0, p1, self.safety_margin_m)
        ]

    @staticmethod
    def _path_length(p0: Point3D, waypoints: tuple[Point3D, ...]) -> float:
        if not waypoints:
            return 0.0
        segs: list[float] = []
        prev = p0
        for wp in waypoints:
            segs.append(math.dist(prev, wp))
            prev = wp
        total = sum(segs)
        if min(segs) == max(segs):
            total = min(segs) * len(segs)
        return total

    def _detour_options(
        self, p0: Point3D, p1: Point3D, blocker_ids: tuple[str, ...], step_m: float
    ) -> list[tuple[RerouteAction, tuple[Point3D, ...]]]:
        dx, dy = p1[0] - p0[0], p1[1] - p0[1]
        horiz = math.hypot(dx, dy)
        if 0.0 < horiz <= 1e-9:
            raise ValueError("horizontal span must exceed 1e-9")
        nx, ny = (-dy / horiz, dx / horiz) if horiz > 1e-9 else (1.0, 0.0)
        mid = ((p0[0] + p1[0]) * 0.5, (p0[1] + p1[1]) * 0.5, (p0[2] + p1[2]) * 0.5)
        anchors = [mid, *((*self._zones[nid].geometry.center_xy(), mid[2]) for nid in blocker_ids)]
        options: list[tuple[RerouteAction, tuple[Point3D, ...]]] = []
        for mult in (1.0, 2.0, 4.0, 8.0):
            off = step_m * mult
            for ax, ay, az in anchors:
                options.append((RerouteAction.DETOUR_LATERAL, ((ax + nx * off, ay + ny * off, az), p1)))
                options.append((RerouteAction.DETOUR_LATERAL, ((ax - nx * off, ay - ny * off, az), p1)))
        tops = [self._zones[nid].geometry.top_clearance_z(self.safety_margin_m) for nid in blocker_ids]
        if all(t is not None for t in tops):
            if step_m * 0.2 < 2.0:
                raise ValueError("climb offset must be at least 2")
            cz = max(t for t in tops if t is not None) + max(step_m * 0.2, 2.0)
            options.append((RerouteAction.CLIMB_ABOVE, ((p0[0], p0[1], cz), (p1[0], p1[1], cz), p1)))
        return options

    def _route_is_clear(
        self, p0: Point3D, waypoints: tuple[Point3D, ...], t_start: float, t_end: float | None
    ) -> bool:
        prev = p0
        for wp in waypoints:
            if self.check_segment(prev, wp, t_start, t_end):
                return False
            prev = wp
        return True

    def advise_reroute(
        self,
        p0: Point3D,
        p1: Point3D,
        t_start: float,
        t_end: float | None = None,
        detour_step_m: float = 25.0,
        max_hold_s: float = 60.0,
    ) -> RerouteAdvisory:
        """Recommend clear, lateral/vertical detour, hold-for-expiry, or abort."""
        if not math.isfinite(detour_step_m) or detour_step_m <= 0.0:
            raise ValueError("detour_step_m must be finite and > 0")
        if not math.isfinite(max_hold_s) or max_hold_s < 0.0:
            raise ValueError("max_hold_s must be finite and >= 0")
        hits = self.check_segment(p0, p1, t_start, t_end)
        if not hits:
            return RerouteAdvisory(RerouteAction.CLEAR, (), (p1,), None)
        blocked_ids = tuple(v.notam_id for v in hits)
        earliest_clear = t_start + max(v.expires_in_s for v in hits)
        valid = [
            (act, wps)
            for act, wps in self._detour_options(p0, p1, blocked_ids, detour_step_m)
            if self._route_is_clear(p0, wps, t_start, t_end)
        ]
        if valid:
            best_act, best_wps = min(valid, key=lambda item: self._path_length(p0, item[1]))
            return RerouteAdvisory(best_act, blocked_ids, best_wps, earliest_clear)
        action = RerouteAction.HOLD_FOR_EXPIRY if (earliest_clear - t_start) <= max_hold_s else RerouteAction.ABORT_BLOCKED
        return RerouteAdvisory(action, blocked_ids, (), earliest_clear)
