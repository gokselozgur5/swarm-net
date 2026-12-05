"""Real-time mission KPI aggregation and SLA scoring for drone swarms."""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
import math


class SlaTier(str, Enum):
    """Mission SLA compliance tier derived from 0-100 SLA score."""

    PLATINUM = "platinum"
    GOLD = "gold"
    SILVER = "silver"
    BRONZE = "bronze"
    BREACH = "breach"


def _require_finite(name: str, value: float) -> None:
    if not math.isfinite(value):
        raise ValueError(f"{name} must be finite")


def _require_unit(name: str, value: float) -> None:
    _require_finite(name, value)
    if not (0.0 <= value <= 1.0):
        raise ValueError(f"{name} must be in [0.0, 1.0]")
