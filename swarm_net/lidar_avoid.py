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


def bin_sectors(scan: LaserScan, num_sectors: int = 36) -> list[SectorBin]:
    """Bin a 360-degree LaserScan into equal angular sectors."""
    if num_sectors <= 0:
        raise ValueError("num_sectors must be positive")
    sector_width = (2.0 * math.pi) / num_sectors
    mins = [math.inf] * num_sectors
    n = len(scan.ranges)
    inc = scan.angle_increment or ((2.0 * math.pi) / n if n else 0.0)
    for i, r in enumerate(scan.ranges):
        if not math.isfinite(r) or r < scan.range_min or r > scan.range_max:
            continue
        angle = (scan.angle_min + i * inc) % (2.0 * math.pi)
        idx = int(angle / sector_width) % num_sectors
        if r < mins[idx]:
            mins[idx] = r
    return [
        SectorBin(i, (i + 0.5) * sector_width, mins[i])
        for i in range(num_sectors)
    ]
