"""3D airspace corridor geometry, reservation, and conflict resolution."""

from __future__ import annotations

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
        if self.radius_m <= 0.0:
            raise ValueError("radius_m must be positive")
        if self.t_end <= self.t_start:
            raise ValueError("t_end must be greater than t_start")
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
