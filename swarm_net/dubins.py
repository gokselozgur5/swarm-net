"""2D Dubins curvature-constrained shortest-path planner."""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum


class DubinsWord(str, Enum):
    """Canonical Dubins path word types."""

    LSL = "LSL"
    RSR = "RSR"
    LSR = "LSR"
    RSL = "RSL"
    RLR = "RLR"
    LRL = "LRL"


@dataclass(frozen=True)
class DubinsPath:
    """Normalized and metric Dubins path solution."""

    word: DubinsWord
    lengths: tuple[float, float, float]
    turn_radius: float

    @property
    def total_length(self) -> float:
        """Total metric path length."""
        return (self.lengths[0] + self.lengths[1] + self.lengths[2]) * self.turn_radius


def _mod2pi(angle: float) -> float:
    """Wrap angle into [0, 2*pi)."""
    return angle % (2.0 * math.pi)
