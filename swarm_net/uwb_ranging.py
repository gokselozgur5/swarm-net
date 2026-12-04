"""UWB inter-drone Two-Way Ranging (TWR) and 3D trilateration."""

from dataclasses import dataclass
from typing import Optional

from swarm_net.models import Vec3

SPEED_OF_LIGHT_MPS = 299_792_458.0


@dataclass(frozen=True)
class UWBConfig:
    """Configuration for UWB ranging and trilateration."""

    speed_of_light: float = SPEED_OF_LIGHT_MPS
    max_range_m: float = 150.0
    min_anchors: int = 4


@dataclass(frozen=True)
class TWRMeasurement:
    """Asymmetric Double-Sided Two-Way Ranging (DS-TWR) timestamps."""

    anchor_id: str
    anchor_pos: Vec3
    t_round1: float
    t_reply1: float
    t_round2: float
    t_reply2: float


@dataclass(frozen=True)
class RangingResult:
    """Estimated 3D position and fit residual from trilateration."""

    position: Vec3
    residual_m: float
    anchors_used: int


def compute_ds_twr_tof(
    t_round1: float,
    t_reply1: float,
    t_round2: float,
    t_reply2: float,
) -> float:
    """Compute time-of-flight using asymmetric DS-TWR formula."""
    denom = t_round1 + t_round2 + t_reply1 + t_reply2
    if denom <= 0.0:
        raise ValueError("Total TWR duration must be positive")
    tof = (t_round1 * t_round2 - t_reply1 * t_reply2) / denom
    return max(0.0, tof)


def estimate_distance(
    measurement: TWRMeasurement,
    config: Optional[UWBConfig] = None,
) -> float:
    """Convert a DS-TWR measurement into distance in meters."""
    cfg = config or UWBConfig()
    tof = compute_ds_twr_tof(
        measurement.t_round1,
        measurement.t_reply1,
        measurement.t_round2,
        measurement.t_reply2,
    )
    return min(tof * cfg.speed_of_light, cfg.max_range_m)
