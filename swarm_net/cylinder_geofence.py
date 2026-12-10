"""3D vertical-cylinder flight-volume geofence with altitude bounds and radial clamp."""

from dataclasses import dataclass
from enum import Enum
import math


class GeofenceStatus(str, Enum):
    INSIDE = "inside"
    WARNING = "warning"
    BREACHED = "breached"


@dataclass(frozen=True)
class CylinderGeofence:
    center_x: float
    center_y: float
    radius: float
    min_alt: float
    max_alt: float
    brake_margin: float = 0.0

    def __post_init__(self) -> None:
        vals = (self.center_x, self.center_y, self.radius, self.min_alt, self.max_alt, self.brake_margin)
        if not all(math.isfinite(v) for v in vals):
            raise ValueError("all geofence parameters must be finite")
        if self.radius <= 0.0:
            raise ValueError("radius must be strictly positive")
        if self.min_alt >= self.max_alt:
            raise ValueError("min_alt must be strictly less than max_alt")
        if self.brake_margin < 0.0 or self.brake_margin >= self.radius:
            raise ValueError("brake_margin must be >= 0 and < radius")

    def classify(self, x: float, y: float, alt: float) -> GeofenceStatus:
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(alt)):
            raise ValueError("coordinates must be finite")
        dist = math.hypot(x - self.center_x, y - self.center_y)
        if dist > self.radius or alt < self.min_alt or alt > self.max_alt:
            return GeofenceStatus.BREACHED
        if (
            dist > self.radius - self.brake_margin
            or alt < self.min_alt + self.brake_margin
            or alt > self.max_alt - self.brake_margin
        ):
            return GeofenceStatus.WARNING
        return GeofenceStatus.INSIDE

    def clamp(self, x: float, y: float, alt: float) -> tuple[float, float, float]:
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(alt)):
            raise ValueError("coordinates must be finite")
        dx, dy = x - self.center_x, y - self.center_y
        dist = math.hypot(dx, dy)
        if dist > self.radius:
            scale = self.radius / dist
            cx, cy = self.center_x + dx * scale, self.center_y + dy * scale
        else:
            cx, cy = x, y
        return (cx, cy, min(max(alt, self.min_alt), self.max_alt))
