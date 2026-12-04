"""360-degree LaserScan sector binning and repulsive field avoidance."""

from dataclasses import dataclass
import math
from typing import Sequence

from swarm_net.models import Vec3


@dataclass(frozen=True)
class LaserScan:
    """360-degree planar LiDAR scan measurement."""

    ranges: Sequence[float]
    angle_min: float = 0.0
    angle_increment: float = 0.0
    range_min: float = 0.1
    range_max: float = 30.0

    def __post_init__(self) -> None:
        if self.range_min <= 0.0:
            raise ValueError("range_min must be positive")
        if self.range_max <= self.range_min:
            raise ValueError("range_max must exceed range_min")


@dataclass(frozen=True)
class SectorBin:
    """Minimum obstacle distance within an angular sector."""

    index: int
    center_angle: float
    min_range: float
