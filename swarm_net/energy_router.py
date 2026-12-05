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


def wind_adjusted_ground_speed(
    direction: Vec3,
    wind: Vec3,
    cruise_speed_mps: float,
) -> float:
    """Compute effective ground speed along direction under a 3D wind vector."""
    if cruise_speed_mps <= 0.0:
        raise ValueError("cruise_speed_mps must be positive")
    dist = math.sqrt(direction.x ** 2 + direction.y ** 2 + direction.z ** 2)
    if dist <= 1e-9:
        return cruise_speed_mps
    ux, uy, uz = direction.x / dist, direction.y / dist, direction.z / dist
    wind_along = ux * wind.x + uy * wind.y + uz * wind.z
    wind_sq = wind.x ** 2 + wind.y ** 2 + wind.z ** 2
    wind_perp_sq = max(0.0, wind_sq - wind_along ** 2)
    air_along_sq = cruise_speed_mps ** 2 - wind_perp_sq
    if air_along_sq <= 0.0:
        return 0.0
    ground_speed = math.sqrt(air_along_sq) + wind_along
    return max(0.0, ground_speed)


def estimate_leg_energy_wh(
    start: Vec3,
    end: Vec3,
    wind: Vec3 = Vec3(0.0, 0.0, 0.0),
    cfg: EnergyRouterConfig = EnergyRouterConfig(),
) -> float:
    """Estimate battery energy in Wh needed to fly from start to end."""
    if cfg.cruise_power_w <= 0.0:
        raise ValueError("cruise_power_w must be positive")
    dist = start.distance_to(end)
    if dist <= 1e-9:
        return 0.0
    delta = Vec3(end.x - start.x, end.y - start.y, end.z - start.z)
    ground_speed = wind_adjusted_ground_speed(delta, wind, cfg.cruise_speed_mps)
    if ground_speed <= 0.0:
        return math.inf
    return ((dist / ground_speed) / 3600.0) * cfg.cruise_power_w
