"""Adaptive expanding-square and parallel-track SAR sweep planner."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math

from swarm_net.models import Vec3


class SweepMode(str, Enum):
    """Supported search-and-rescue sweep geometries."""

    EXPANDING_SQUARE = "expanding_square"
    PARALLEL_TRACK = "parallel_track"


class DetectionModel(str, Enum):
    """Probability-of-detection (POD) models as a function of coverage factor."""

    IAMSAR = "iamsar"
    RANDOM = "random"
    DEFINITE = "definite"


def _require_finite(value: float, name: str) -> None:
    if not math.isfinite(value):
        raise ValueError(f"{name} must be finite")


def _require_positive(value: float, name: str) -> None:
    _require_finite(value, name)
    if value <= 0.0:
        raise ValueError(f"{name} must be positive")


@dataclass(frozen=True)
class WindDrift:
    """Ambient wind and target surface drift parameters in ENU coordinates."""

    wind_x_mps: float = 0.0
    wind_y_mps: float = 0.0
    target_drift_x_mps: float = 0.0
    target_drift_y_mps: float = 0.0
    datum_elapsed_s: float = 0.0

    def __post_init__(self) -> None:
        for attr in ("wind_x_mps", "wind_y_mps", "target_drift_x_mps", "target_drift_y_mps", "datum_elapsed_s"):
            _require_finite(getattr(self, attr), attr)
        if self.datum_elapsed_s < 0.0:
            raise ValueError("datum_elapsed_s must be non-negative")


@dataclass(frozen=True)
class SweepWaypoint:
    """Navigable SAR waypoint with ground speed, heading, crab angle, and ETA."""

    position: Vec3
    eta_s: float
    ground_speed_mps: float
    heading_rad: float
    crab_angle_rad: float


@dataclass(frozen=True)
class SweepLeg:
    """Single wind-compensated sweep segment between consecutive waypoints."""

    index: int
    start: Vec3
    end: Vec3
    length_m: float
    duration_s: float
    heading_rad: float
    crab_angle_rad: float
    ground_speed_mps: float
