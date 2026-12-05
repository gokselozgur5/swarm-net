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
