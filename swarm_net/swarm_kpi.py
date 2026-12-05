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


@dataclass(frozen=True)
class KpiWeights:
    """Relative weights assigned to each mission KPI dimension."""

    packet_loss: float = 0.25
    energy_efficiency: float = 0.20
    formation_error: float = 0.25
    completion_rate: float = 0.30

    def __post_init__(self) -> None:
        fields = (
            ("packet_loss", self.packet_loss),
            ("energy_efficiency", self.energy_efficiency),
            ("formation_error", self.formation_error),
            ("completion_rate", self.completion_rate),
        )
        for name, val in fields:
            _require_finite(name, val)
            if val < 0.0:
                raise ValueError(f"{name} weight must be >= 0")
        if sum(val for _, val in fields) <= 0.0:
            raise ValueError("sum of KPI weights must be > 0")

    def normalized(self) -> tuple[float, float, float, float]:
        """Return weights scaled so their sum equals 1.0."""
        total = (
            self.packet_loss
            + self.energy_efficiency
            + self.formation_error
            + self.completion_rate
        )
        return (
            self.packet_loss / total,
            self.energy_efficiency / total,
            self.formation_error / total,
            self.completion_rate / total,
        )
