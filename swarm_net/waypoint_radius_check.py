"""3D cylindrical/spherical waypoint acceptance-radius checker."""

from dataclasses import dataclass
from enum import Enum
import math
from typing import Optional, Tuple

Vec3 = Tuple[float, float, float]


class RadiusMode(str, Enum):
    SPHERICAL = "spherical"
    CYLINDRICAL = "cylindrical"


class WaypointStatus(str, Enum):
    APPROACHING = "approaching"
    DWELLING = "dwelling"
    REACHED = "reached"
    OVERSHOT = "overshot"


@dataclass(frozen=True)
class WaypointRadiusConfig:
    mode: RadiusMode = RadiusMode.CYLINDRICAL
    horizontal_radius_m: float = 5.0
    vertical_radius_m: float = 2.0
    dwell_time_s: float = 0.0

    def validate(self) -> None:
        if not (math.isfinite(self.horizontal_radius_m) and math.isfinite(self.vertical_radius_m)):
            raise ValueError("Radius must be finite")
        if self.horizontal_radius_m <= 0.0 or self.vertical_radius_m <= 0.0:
            raise ValueError("Radius must be positive")
        if not math.isfinite(self.dwell_time_s) or self.dwell_time_s < 0.0:
            raise ValueError("Dwell time must be finite and non-negative")


class WaypointRadiusChecker:
    def __init__(self, config: WaypointRadiusConfig) -> None:
        config.validate()
        self._config = config
        self._dwell_elapsed_s = 0.0
        self._prev_pos: Optional[Vec3] = None

    def update(self, pos: Vec3, target: Vec3, prev_wp: Optional[Vec3] = None, dt_s: float = 0.0) -> WaypointStatus:
        if not math.isfinite(dt_s) or dt_s < 0.0 or any(not math.isfinite(v) for v in (*pos, *target)):
            raise ValueError("Inputs and dt_s must be finite with dt_s >= 0")
        dx, dy, dz = pos[0] - target[0], pos[1] - target[1], pos[2] - target[2]
        inside = (
            math.hypot(dx, dy) <= self._config.horizontal_radius_m and abs(dz) <= self._config.vertical_radius_m
            if self._config.mode == RadiusMode.CYLINDRICAL
            else math.sqrt(dx * dx + dy * dy + dz * dz) <= self._config.horizontal_radius_m
        )
        if inside:
            self._dwell_elapsed_s += dt_s
            self._prev_pos = pos
            return WaypointStatus.REACHED if self._dwell_elapsed_s >= self._config.dwell_time_s else WaypointStatus.DWELLING
        self._dwell_elapsed_s = 0.0
        origin = prev_wp if prev_wp is not None else self._prev_pos
        overshot = False
        if origin is not None:
            seg = (target[0] - origin[0], target[1] - origin[1], target[2] - origin[2])
            overshot = (seg[0] * dx + seg[1] * dy + seg[2] * dz) > 0.0
        self._prev_pos = pos
        return WaypointStatus.OVERSHOT if overshot else WaypointStatus.APPROACHING
