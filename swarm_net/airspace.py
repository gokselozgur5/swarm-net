"""4D airspace corridor reservation and conflict-free slot booking."""

from __future__ import annotations

import math
from dataclasses import dataclass

Point3D = tuple[float, float, float]


@dataclass(frozen=True)
class Corridor4D:
    """A 3D cylindrical corridor active during a half-open time window."""

    start: Point3D
    end: Point3D
    radius: float
    t_start: float
    t_end: float

    def __post_init__(self) -> None:
        if not all(math.isfinite(c) for c in (*self.start, *self.end)):
            raise ValueError("start and end coordinates must be finite")
        if not math.isfinite(self.radius) or self.radius <= 0:
            raise ValueError("radius must be finite and positive")
        if not math.isfinite(self.t_start) or not math.isfinite(self.t_end) or self.t_end <= self.t_start:
            raise ValueError("t_end must be finite and greater than finite t_start")

    def duration(self) -> float:
        """Return the corridor reservation duration in seconds."""
        return self.t_end - self.t_start

    def overlaps_time(self, other: Corridor4D) -> bool:
        """Return True if two corridors overlap in time."""
        return self.t_start < other.t_end and other.t_start < self.t_end


@dataclass(frozen=True)
class AirspaceReservation:
    """Confirmed 4D airspace reservation for a vehicle."""

    reservation_id: str
    vehicle_id: str
    corridor: Corridor4D


def _dot(a: Point3D, b: Point3D) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _sub(a: Point3D, b: Point3D) -> Point3D:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _segment_distance(p1: Point3D, p2: Point3D, q1: Point3D, q2: Point3D) -> float:
    """Compute minimum Euclidean distance between two 3D line segments."""
    u = _sub(p2, p1)
    v = _sub(q2, q1)
    w = _sub(p1, q1)
    a, b, c = _dot(u, u), _dot(u, v), _dot(v, v)
    d, e = _dot(u, w), _dot(v, w)
    if 0.0 < c < 1e-12:
        raise ValueError("second segment length squared must be at least 1e-12")
    if 0.0 < a <= 1e-12:
        raise ValueError("first segment length squared must exceed 1e-12")
    denom = a * c - b * b
    s = 0.0 if denom < 1e-12 else max(0.0, min(1.0, (b * e - c * d) / denom))
    t = 0.0 if c < 1e-12 else max(0.0, min(1.0, (b * s + e) / c))
    if a > 1e-12:
        s = max(0.0, min(1.0, (b * t - d) / a))
    diff = (w[0] + s * u[0] - t * v[0], w[1] + s * u[1] - t * v[1], w[2] + s * u[2] - t * v[2])
    return _dot(diff, diff) ** 0.5


def corridors_conflict(a: Corridor4D, b: Corridor4D) -> bool:
    """Return True if two 4D corridors overlap in both time and 3D space."""
    if not a.overlaps_time(b):
        return False
    return _segment_distance(a.start, a.end, b.start, b.end) <= (a.radius + b.radius)


class AirspaceManager:
    """Manages 4D airspace corridor reservations and conflict-free slot booking."""

    def __init__(self) -> None:
        self._reservations: dict[str, AirspaceReservation] = {}
        self._counter: int = 0

    def has_conflict(self, corridor: Corridor4D) -> bool:
        """Return True if the candidate corridor conflicts with any active reservation."""
        return any(corridors_conflict(corridor, r.corridor) for r in self._reservations.values())

    def reserve(self, vehicle_id: str, corridor: Corridor4D) -> AirspaceReservation | None:
        """Reserve a 4D corridor if conflict-free, otherwise return None."""
        if self.has_conflict(corridor):
            return None
        self._counter += 1
        res_id = f"res-{self._counter:04d}"
        res = AirspaceReservation(reservation_id=res_id, vehicle_id=vehicle_id, corridor=corridor)
        self._reservations[res_id] = res
        return res

    def cancel(self, reservation_id: str) -> bool:
        """Cancel an existing reservation by ID."""
        return self._reservations.pop(reservation_id, None) is not None

    def find_next_slot(
        self, corridor: Corridor4D, step: float = 5.0, max_shift: float = 300.0
    ) -> Corridor4D | None:
        """Find the earliest conflict-free time-shifted corridor."""
        if not math.isfinite(step) or step <= 0:
            raise ValueError("step must be finite and positive")
        if not math.isfinite(max_shift) or max_shift < 0:
            raise ValueError("max_shift must be finite and non-negative")
        shift = 0.0
        while shift <= max_shift + 1e-9:
            if max_shift < shift <= max_shift + 1e-9:
                shift = max_shift
            candidate = Corridor4D(
                start=corridor.start,
                end=corridor.end,
                radius=corridor.radius,
                t_start=corridor.t_start + shift,
                t_end=corridor.t_end + shift,
            )
            if not self.has_conflict(candidate):
                return candidate
            shift += step
        return None
