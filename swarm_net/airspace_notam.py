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
        if self.radius_m <= 0.0 or not math.isfinite(self.min_z_m) or self.max_z_m < self.min_z_m:
            raise ValueError("TfrCylinder requires radius_m > 0 and min_z_m <= max_z_m")

    def center_xy(self) -> tuple[float, float]:
        return (self.center_x, self.center_y)

    def top_clearance_z(self, margin_m: float) -> float | None:
        return self.max_z_m + margin_m if math.isfinite(self.max_z_m) else None

    def contains(self, point: Point3D, margin_m: float = 0.0) -> bool:
        """Return True if point lies inside cylinder expanded by margin_m."""
        _validate_point(point, "point")
        in_z = self.min_z_m - margin_m <= point[2] <= self.max_z_m + margin_m
        return in_z and math.hypot(point[0] - self.center_x, point[1] - self.center_y) <= self.radius_m + margin_m

    def intersects_segment(self, p0: Point3D, p1: Point3D, margin_m: float = 0.0) -> bool:
        """Return True if 3D segment [p0, p1] intersects cylinder plus margin_m."""
        _validate_point(p0, "p0")
        _validate_point(p1, "p1")
        clipped = _clip_axis(p0[2], p1[2] - p0[2], self.min_z_m - margin_m, self.max_z_m + margin_m, 0.0, 1.0)
        if clipped is None:
            return False
        t_lo, t_hi = clipped
        dx, dy = p1[0] - p0[0], p1[1] - p0[1]
        ax, ay, sx, sy = p0[0] + t_lo * dx, p0[1] + t_lo * dy, (t_hi - t_lo) * dx, (t_hi - t_lo) * dy
        ss = sx * sx + sy * sy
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
        return all(self.min_corner[i] - margin_m <= point[i] <= self.max_corner[i] + margin_m for i in range(3))

    def intersects_segment(self, p0: Point3D, p1: Point3D, margin_m: float = 0.0) -> bool:
        """Return True if 3D segment [p0, p1] intersects box plus margin_m."""
        _validate_point(p0, "p0")
        _validate_point(p1, "p1")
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
