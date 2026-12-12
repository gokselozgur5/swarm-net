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
        if not math.isfinite(self.range_min):
            raise ValueError("range_min must be finite")
        if self.range_min <= 0.0:
            raise ValueError("range_min must be positive")
        if not math.isfinite(self.range_max):
            raise ValueError("range_max must be finite")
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


def compute_repulsive_field(
    sectors: Sequence[SectorBin],
    influence_radius: float = 3.0,
    gain: float = 1.0,
) -> Vec3:
    """Compute net 2D repulsive force vector from binned LiDAR sectors."""
    if not math.isfinite(influence_radius):
        raise ValueError("influence_radius must be finite")
    if influence_radius <= 0.0:
        raise ValueError("influence_radius must be positive")
    if not math.isfinite(gain):
        raise ValueError("gain must be finite")
    fx = 0.0
    fy = 0.0
    for s in sectors:
        if not math.isfinite(s.min_range) or s.min_range >= influence_radius:
            continue
        if s.min_range < 1e-6:
            raise ValueError("min_range must be at least 1e-6")
        d = max(s.min_range, 1e-6)
        mag = gain * (1.0 / d - 1.0 / influence_radius) / (d * d)
        fx -= mag * math.cos(s.center_angle)
        fy -= mag * math.sin(s.center_angle)
    return Vec3(fx, fy, 0.0)
