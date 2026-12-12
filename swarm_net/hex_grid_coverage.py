"""Axial/cube hexagonal grid converter and multi-UAV coverage planner."""

from dataclasses import dataclass
import math
from typing import Iterable, List, Tuple

SQRT_3 = math.sqrt(3.0)


@dataclass(frozen=True, order=True)
class HexCoord:
    q: int
    r: int


@dataclass(frozen=True)
class HexGridConfig:
    hex_radius_m: float

    def __post_init__(self) -> None:
        if not math.isfinite(self.hex_radius_m) or self.hex_radius_m <= 0.0:
            raise ValueError("hex_radius_m must be finite and positive")


@dataclass(frozen=True)
class UavSensor:
    id: int
    x_m: float
    y_m: float
    sensor_radius_m: float


def axial_to_cartesian(coord: HexCoord, cfg: HexGridConfig) -> Tuple[float, float]:
    x = cfg.hex_radius_m * SQRT_3 * (coord.q + coord.r * 0.5)
    y = cfg.hex_radius_m * 1.5 * coord.r
    return x, y


def cartesian_to_axial(x_m: float, y_m: float, cfg: HexGridConfig) -> HexCoord:
    qf = (SQRT_3 / 3.0 * x_m - y_m / 3.0) / cfg.hex_radius_m
    rf = (2.0 / 3.0 * y_m) / cfg.hex_radius_m
    sf = -qf - rf
    rq = int(math.floor(qf + 0.5)) if qf >= 0.0 else -int(math.floor(-qf + 0.5))
    rr = int(math.floor(rf + 0.5)) if rf >= 0.0 else -int(math.floor(-rf + 0.5))
    rs = int(math.floor(sf + 0.5)) if sf >= 0.0 else -int(math.floor(-sf + 0.5))
    dq, dr, ds = abs(rq - qf), abs(rr - rf), abs(rs - sf)
    if dq > dr and dq > ds:
        rq = -rr - rs
    elif dr > ds:
        rr = -rq - rs
    return HexCoord(int(rq), int(rr))


def cube_distance(a: HexCoord, b: HexCoord) -> int:
    return max(abs(a.q - b.q), abs(a.r - b.r), abs((a.q + a.r) - (b.q + b.r)))


def hex_disk(center: HexCoord, radius: int) -> List[HexCoord]:
    if radius < 0:
        return []
    return [
        HexCoord(center.q + dq, center.r + dr)
        for dq in range(-radius, radius + 1)
        for dr in range(max(-radius, -dq - radius), min(radius, -dq + radius) + 1)
    ]


def plan_uav_coverage(uavs: Iterable[UavSensor], cfg: HexGridConfig) -> List[HexCoord]:
    covered = set()
    for uav in uavs:
        if not (math.isfinite(uav.x_m) and math.isfinite(uav.y_m) and math.isfinite(uav.sensor_radius_m)) or uav.sensor_radius_m < 0.0:
            raise ValueError("invalid UAV sensor parameters")
        center = cartesian_to_axial(uav.x_m, uav.y_m, cfg)
        max_k = math.ceil(uav.sensor_radius_m / cfg.hex_radius_m) + 1
        for cell in hex_disk(center, max_k):
            cx, cy = axial_to_cartesian(cell, cfg)
            if math.hypot(cx - uav.x_m, cy - uav.y_m) <= uav.sensor_radius_m:
                covered.add(cell)
    return sorted(covered)
