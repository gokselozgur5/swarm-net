"""Energy-aware task and relay re-routing under wind and battery margins."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Sequence

from .models import Vec3


@dataclass(frozen=True)
class EnergyRouterConfig:
    """Configuration parameters for energy-aware routing decisions."""

    cruise_speed_mps: float = 12.0
    cruise_power_w: float = 180.0
    rth_reserve_wh: float = 15.0
    min_handoff_margin_wh: float = 8.0


@dataclass(frozen=True)
class EnergyNode:
    """Energy and location snapshot of a swarm node."""

    node_id: str
    position: Vec3
    remaining_wh: float
    home: Vec3 = Vec3(0.0, 0.0, 0.0)
    alive: bool = True


@dataclass(frozen=True)
class RouteDecision:
    """Result of evaluating energy feasibility and relay handoff."""

    needs_rth: bool
    return_cost_wh: float
    target_cost_wh: float
    margin_wh: float
    handoff_node_id: str | None
    reason: str
