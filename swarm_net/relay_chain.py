"""Multi-hop airborne RF relay chain positioning."""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class Point3D:
    """3D coordinate in meters (x, y, z)."""

    x: float
    y: float
    z: float


@dataclass(frozen=True)
class ChainConfig:
    """Configuration for multi-hop RF relay chain planning."""

    max_hop_range_m: float = 1500.0
    min_altitude_m: float = 50.0
    tx_power_dbm: float = 20.0
    path_loss_exp: float = 2.2
    rx_sensitivity_dbm: float = -85.0


@dataclass(frozen=True)
class RelayPlan:
    """Planned relay chain positions and link quality metrics."""

    relays: list[Point3D]
    hop_distances_m: list[float]
    min_margin_db: float
    is_feasible: bool


def distance_3d(a: Point3D, b: Point3D) -> float:
    """Return Euclidean distance in meters between two 3D points."""
    return math.sqrt((b.x - a.x) ** 2 + (b.y - a.y) ** 2 + (b.z - a.z) ** 2)


def required_relays(total_distance_m: float, max_hop_range_m: float) -> int:
    """Return minimum number of intermediate relay nodes needed."""
    if max_hop_range_m <= 0:
        raise ValueError("max_hop_range_m must be positive")
    if total_distance_m <= max_hop_range_m:
        return 0
    return math.ceil(total_distance_m / max_hop_range_m) - 1
