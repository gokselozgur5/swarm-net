"""4D airspace corridor reservation and conflict-free slot booking."""

from __future__ import annotations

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
        if self.radius <= 0:
            raise ValueError("radius must be positive")
        if self.t_end <= self.t_start:
            raise ValueError("t_end must be greater than t_start")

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
