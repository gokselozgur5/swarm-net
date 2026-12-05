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
