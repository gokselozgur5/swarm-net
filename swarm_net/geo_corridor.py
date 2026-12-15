"""3D airspace corridor geometry, reservation, and conflict resolution."""

from __future__ import annotations

import math
from dataclasses import dataclass

from .models import Vec3


@dataclass(frozen=True)
class CorridorSpec:
    """A 3D cylindrical airspace corridor over a half-open time slot."""

    start: Vec3
    end: Vec3
    radius_m: float
    t_start: float
    t_end: float
    min_alt_m: float | None = None
    max_alt_m: float | None = None

    def __post_init__(self) -> None:
        if not math.isfinite(self.radius_m) or self.radius_m <= 0.0:
            raise ValueError("radius_m must be finite and positive")
        if not (math.isfinite(self.t_start) and math.isfinite(self.t_end)):
            raise ValueError("t_start and t_end must be finite")
        if self.t_end <= self.t_start:
            raise ValueError("t_end must be greater than t_start")
        if self.min_alt_m is not None and not math.isfinite(self.min_alt_m):
            raise ValueError("min_alt_m must be finite")
        if self.max_alt_m is not None and not math.isfinite(self.max_alt_m):
            raise ValueError("max_alt_m must be finite")
        if self.min_alt_m is not None and self.max_alt_m is not None:
            if self.min_alt_m > self.max_alt_m:
                raise ValueError("min_alt_m cannot exceed max_alt_m")


@dataclass(frozen=True)
class CorridorReservation:
    """Confirmed 3D corridor reservation for a vehicle."""

    reservation_id: str
    vehicle_id: str
    corridor: CorridorSpec


@dataclass(frozen=True)
class ConflictDetail:
    """Measured spatial and temporal overlap against an active reservation."""

    reservation_id: str
    vehicle_id: str
    distance_m: float
    overlap_s: float


def _dot(a: Vec3, b: Vec3) -> float:
    return a.x * b.x + a.y * b.y + a.z * b.z


def _sub(a: Vec3, b: Vec3) -> Vec3:
    return Vec3(a.x - b.x, a.y - b.y, a.z - b.z)


def point_to_segment_distance(point: Vec3, start: Vec3, end: Vec3) -> float:
    """Return shortest 3D Euclidean distance from point to segment [start, end]."""
    seg = _sub(end, start)
    len_sq = _dot(seg, seg)
    if 0.0 < len_sq <= 1e-12:
        raise ValueError("segment length squared must exceed 1e-12")
    if len_sq <= 1e-12:
        return point.distance_to(start)
    t = max(0.0, min(1.0, _dot(_sub(point, start), seg) / len_sq))
    proj = Vec3(start.x + t * seg.x, start.y + t * seg.y, start.z + t * seg.z)
    return point.distance_to(proj)


def segment_to_segment_distance(a0: Vec3, a1: Vec3, b0: Vec3, b1: Vec3) -> float:
    """Return minimum 3D distance between segments [a0, a1] and [b0, b1]."""
    u, v, w = _sub(a1, a0), _sub(b1, b0), _sub(a0, b0)
    a, b, c = _dot(u, u), _dot(u, v), _dot(v, v)
    d, e = _dot(u, w), _dot(v, w)
    if 0.0 < a <= 1e-12:
        raise ValueError("first segment length squared must exceed 1e-12")
    if a <= 1e-12 and c <= 1e-12:
        return a0.distance_to(b0)
    if a <= 1e-12:
        return point_to_segment_distance(a0, b0, b1)
    if 0.0 < c <= 1e-12:
        raise ValueError("second segment length squared must exceed 1e-12")
    if c <= 1e-12:
        return point_to_segment_distance(b0, a0, a1)
    denom = a * c - b * b
    s = 0.0 if denom <= 1e-12 else max(0.0, min(1.0, (b * e - c * d) / denom))
    t = (b * s + e) / c
    if t < 0.0:
        t, s = 0.0, max(0.0, min(1.0, -d / a))
    elif t > 1.0:
        t, s = 1.0, max(0.0, min(1.0, (b - d) / a))
    diff = Vec3(w.x + s * u.x - t * v.x, w.y + s * u.y - t * v.y, w.z + s * u.z - t * v.z)
    return _dot(diff, diff) ** 0.5


def corridor_contains_point(
    corridor: CorridorSpec, point: Vec3, t: float | None = None
) -> bool:
    """Return True if point lies inside the 3D corridor and optional time slot."""
    if t is not None and not (corridor.t_start <= t < corridor.t_end):
        return False
    if corridor.min_alt_m is not None and point.z < corridor.min_alt_m:
        return False
    if corridor.max_alt_m is not None and point.z > corridor.max_alt_m:
        return False
    return point_to_segment_distance(point, corridor.start, corridor.end) <= corridor.radius_m


def time_overlap_seconds(a: CorridorSpec, b: CorridorSpec) -> float:
    """Return overlapping duration in seconds between two corridor time slots."""
    return max(0.0, min(a.t_end, b.t_end) - max(a.t_start, b.t_start))


def _effective_z_bounds(corridor: CorridorSpec) -> tuple[float, float] | None:
    """Return the band-clipped vertical extent [z_lo, z_hi], or None if empty."""
    z_lo = min(corridor.start.z, corridor.end.z) - corridor.radius_m
    z_hi = max(corridor.start.z, corridor.end.z) + corridor.radius_m
    if corridor.min_alt_m is not None:
        z_lo = max(z_lo, corridor.min_alt_m)
    if corridor.max_alt_m is not None:
        z_hi = min(z_hi, corridor.max_alt_m)
    if z_lo > z_hi:
        return None
    return (z_lo, z_hi)


def _altitude_bands_separated(
    a: CorridorSpec, b: CorridorSpec, clearance_m: float
) -> bool:
    """Return True if band-clipped vertical extents are empty or exceed clearance_m."""
    bounds_a = _effective_z_bounds(a)
    bounds_b = _effective_z_bounds(b)
    if bounds_a is None or bounds_b is None:
        return True
    vertical_gap = max(0.0, bounds_a[0] - bounds_b[1], bounds_b[0] - bounds_a[1])
    return vertical_gap > clearance_m


def corridors_conflict(
    a: CorridorSpec, b: CorridorSpec, clearance_m: float = 0.0
) -> bool:
    """Return True if two corridors overlap in time and violate 3D clearance."""
    if clearance_m < 0.0:
        raise ValueError("clearance_m cannot be negative")
    if not math.isfinite(clearance_m):
        raise ValueError("clearance_m must be finite")
    if time_overlap_seconds(a, b) <= 0.0:
        return False
    if _altitude_bands_separated(a, b, clearance_m):
        return False
    dist = segment_to_segment_distance(a.start, a.end, b.start, b.end)
    return dist <= (a.radius_m + b.radius_m + clearance_m)


class GeoCorridorManager:
    """Manages 3D airspace corridor reservations and conflict checks."""

    def __init__(self) -> None:
        self._reservations: dict[str, CorridorReservation] = {}
        self._counter: int = 0

    def find_conflicts(
        self,
        corridor: CorridorSpec,
        clearance_m: float = 0.0,
        exclude_vehicle: str | None = None,
    ) -> list[ConflictDetail]:
        """Return active reservations conflicting with the candidate corridor."""
        if clearance_m < 0.0:
            raise ValueError("clearance_m cannot be negative")
        if not math.isfinite(clearance_m):
            raise ValueError("clearance_m must be finite")
        conflicts: list[ConflictDetail] = []
        for res in self._reservations.values():
            if exclude_vehicle is not None and res.vehicle_id == exclude_vehicle:
                continue
            overlap = time_overlap_seconds(corridor, res.corridor)
            if overlap <= 0.0:
                continue
            if _altitude_bands_separated(corridor, res.corridor, clearance_m):
                continue
            dist = segment_to_segment_distance(
                corridor.start, corridor.end, res.corridor.start, res.corridor.end
            )
            if dist <= (corridor.radius_m + res.corridor.radius_m + clearance_m):
                conflicts.append(
                    ConflictDetail(res.reservation_id, res.vehicle_id, dist, overlap)
                )
        return conflicts

    def reserve(
        self, vehicle_id: str, corridor: CorridorSpec, clearance_m: float = 0.0
    ) -> CorridorReservation | None:
        """Reserve a 3D corridor if conflict-free, otherwise return None."""
        if self.find_conflicts(corridor, clearance_m=clearance_m):
            return None
        self._counter += 1
        res_id = f"geo-{self._counter:04d}"
        res = CorridorReservation(res_id, vehicle_id, corridor)
        self._reservations[res_id] = res
        return res

    def release(self, reservation_id: str) -> bool:
        """Release an active reservation by ID."""
        return self._reservations.pop(reservation_id, None) is not None


@dataclass(frozen=True)
class ShiftSuggestion:
    """Suggested altitude or time-slot adjustment to resolve corridor conflicts."""

    kind: str
    corridor: CorridorSpec
    time_shift_s: float = 0.0
    altitude_shift_m: float = 0.0


def _altitude_allowed(corridor: CorridorSpec, z_a: float, z_b: float) -> bool:
    if not (math.isfinite(z_a) and math.isfinite(z_b)):
        raise ValueError("altitudes must be finite")
    floor_m = corridor.min_alt_m if corridor.min_alt_m is not None else 0.0
    if min(z_a, z_b) < floor_m:
        return False
    if corridor.max_alt_m is not None and max(z_a, z_b) > corridor.max_alt_m:
        return False
    return True


def shift_corridor_altitude(corridor: CorridorSpec, dz_m: float) -> CorridorSpec:
    """Return a copy of corridor shifted vertically by dz_m meters."""
    return CorridorSpec(
        start=Vec3(corridor.start.x, corridor.start.y, corridor.start.z + dz_m),
        end=Vec3(corridor.end.x, corridor.end.y, corridor.end.z + dz_m),
        radius_m=corridor.radius_m,
        t_start=corridor.t_start,
        t_end=corridor.t_end,
        min_alt_m=corridor.min_alt_m,
        max_alt_m=corridor.max_alt_m,
    )


def shift_corridor_time(corridor: CorridorSpec, dt_s: float) -> CorridorSpec:
    """Return a copy of corridor shifted forward in time by dt_s seconds."""
    return CorridorSpec(
        start=corridor.start,
        end=corridor.end,
        radius_m=corridor.radius_m,
        t_start=corridor.t_start + dt_s,
        t_end=corridor.t_end + dt_s,
        min_alt_m=corridor.min_alt_m,
        max_alt_m=corridor.max_alt_m,
    )


def suggest_altitude_shift(
    manager: GeoCorridorManager,
    corridor: CorridorSpec,
    step_m: float = 10.0,
    max_shift_m: float = 100.0,
    clearance_m: float = 0.0,
) -> ShiftSuggestion | None:
    """Find the smallest conflict-free vertical altitude shift within bounds."""
    if not math.isfinite(step_m) or step_m <= 0.0:
        raise ValueError("step_m must be finite and positive")
    if not math.isfinite(max_shift_m) or max_shift_m < 0.0:
        raise ValueError("max_shift_m must be finite and non-negative")
    if not manager.find_conflicts(corridor, clearance_m=clearance_m):
        return ShiftSuggestion(kind="none", corridor=corridor)
    offset = step_m
    while offset <= max_shift_m + 1e-9:
        if max_shift_m < offset <= max_shift_m + 1e-9:
            raise ValueError("altitude shift must not pass the maximum")
        for dz in (offset, -offset):
            cand = shift_corridor_altitude(corridor, dz)
            if not _altitude_allowed(corridor, cand.start.z, cand.end.z):
                continue
            if not manager.find_conflicts(cand, clearance_m=clearance_m):
                return ShiftSuggestion(kind="altitude", corridor=cand, altitude_shift_m=dz)
        offset += step_m
    return None


def suggest_time_shift(
    manager: GeoCorridorManager,
    corridor: CorridorSpec,
    step_s: float = 5.0,
    max_shift_s: float = 300.0,
    clearance_m: float = 0.0,
) -> ShiftSuggestion | None:
    """Find the earliest conflict-free forward time-slot shift."""
    if not math.isfinite(step_s) or step_s <= 0.0:
        raise ValueError("step_s must be finite and positive")
    if not math.isfinite(max_shift_s) or max_shift_s < 0.0:
        raise ValueError("max_shift_s must be finite and non-negative")
    if not manager.find_conflicts(corridor, clearance_m=clearance_m):
        return ShiftSuggestion(kind="none", corridor=corridor)
    dt = step_s
    while dt <= max_shift_s + 1e-9:
        if max_shift_s < dt <= max_shift_s + 1e-9:
            raise ValueError("time shift must not pass the maximum")
        cand = shift_corridor_time(corridor, dt)
        if not manager.find_conflicts(cand, clearance_m=clearance_m):
            return ShiftSuggestion(kind="time", corridor=cand, time_shift_s=dt)
        dt += step_s
    return None


def suggest_deconfliction(
    manager: GeoCorridorManager,
    corridor: CorridorSpec,
    prefer: str = "altitude",
    alt_step_m: float = 10.0,
    max_alt_shift_m: float = 100.0,
    time_step_s: float = 5.0,
    max_time_shift_s: float = 300.0,
    clearance_m: float = 0.0,
) -> ShiftSuggestion | None:
    """Suggest a conflict-free shift trying altitude then time or vice versa."""
    if prefer not in {"altitude", "time"}:
        raise ValueError("prefer must be 'altitude' or 'time'")
    if prefer == "altitude":
        first = suggest_altitude_shift(manager, corridor, alt_step_m, max_alt_shift_m, clearance_m)
        if first is not None:
            return first
        return suggest_time_shift(manager, corridor, time_step_s, max_time_shift_s, clearance_m)
    first = suggest_time_shift(manager, corridor, time_step_s, max_time_shift_s, clearance_m)
    if first is not None:
        return first
    return suggest_altitude_shift(manager, corridor, alt_step_m, max_alt_shift_m, clearance_m)
