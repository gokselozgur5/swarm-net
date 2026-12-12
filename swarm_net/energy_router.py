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
    if not math.isfinite(cruise_speed_mps):
        raise ValueError("cruise_speed_mps must be finite")
    if cruise_speed_mps <= 0.0:
        raise ValueError("cruise_speed_mps must be positive")
    if not all(math.isfinite(c) for c in (direction.x, direction.y, direction.z)):
        raise ValueError("direction must be finite")
    dist = math.sqrt(direction.x ** 2 + direction.y ** 2 + direction.z ** 2)
    if 0.0 < dist <= 1e-9:
        raise ValueError("direction length must exceed 1e-9")
    if dist <= 1e-9:
        return cruise_speed_mps
    ux, uy, uz = direction.x / dist, direction.y / dist, direction.z / dist
    if not all(math.isfinite(c) for c in (wind.x, wind.y, wind.z)):
        raise ValueError("wind must be finite")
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
    if not math.isfinite(cfg.cruise_power_w):
        raise ValueError("cruise_power_w must be finite")
    if cfg.cruise_power_w <= 0.0:
        raise ValueError("cruise_power_w must be positive")
    dist = start.distance_to(end)
    if 0.0 < dist <= 1e-9:
        raise ValueError("leg length must exceed 1e-9")
    if dist <= 1e-9:
        return 0.0
    delta = Vec3(end.x - start.x, end.y - start.y, end.z - start.z)
    ground_speed = wind_adjusted_ground_speed(delta, wind, cfg.cruise_speed_mps)
    if ground_speed <= 0.0:
        return math.inf
    return ((dist / ground_speed) / 3600.0) * cfg.cruise_power_w


def remaining_wh_margin(
    node: EnergyNode,
    target: Vec3,
    wind: Vec3 = Vec3(0.0, 0.0, 0.0),
    cfg: EnergyRouterConfig = EnergyRouterConfig(),
) -> float:
    """Return remaining battery Wh margin after reaching target and returning home."""
    go_wh = estimate_leg_energy_wh(node.position, target, wind, cfg)
    return_wh = estimate_leg_energy_wh(target, node.home, wind, cfg)
    if math.isinf(go_wh) or math.isinf(return_wh):
        return -math.inf
    return node.remaining_wh - (go_wh + return_wh + cfg.rth_reserve_wh)


def should_trigger_rth(
    node: EnergyNode,
    wind: Vec3 = Vec3(0.0, 0.0, 0.0),
    cfg: EnergyRouterConfig = EnergyRouterConfig(),
) -> bool:
    """Return True when node must return home immediately or is offline."""
    if not math.isfinite(node.remaining_wh):
        raise ValueError("remaining_wh must be finite")
    if not node.alive:
        return True
    if not math.isfinite(cfg.rth_reserve_wh):
        raise ValueError("rth_reserve_wh must be finite")
    home_wh = estimate_leg_energy_wh(node.position, node.home, wind, cfg)
    return node.remaining_wh <= home_wh + cfg.rth_reserve_wh


def select_handoff_candidate(
    current: EnergyNode,
    target: Vec3,
    candidates: Sequence[EnergyNode],
    wind: Vec3 = Vec3(0.0, 0.0, 0.0),
    cfg: EnergyRouterConfig = EnergyRouterConfig(),
) -> str | None:
    """Pick the alive candidate with highest feasible Wh margin for target."""
    if not math.isfinite(cfg.min_handoff_margin_wh):
        raise ValueError("min_handoff_margin_wh must be finite")
    viable: list[tuple[float, str]] = []
    for cand in candidates:
        if not cand.alive or cand.node_id == current.node_id:
            continue
        margin = remaining_wh_margin(cand, target, wind, cfg)
        if margin >= cfg.min_handoff_margin_wh:
            viable.append((margin, cand.node_id))
    if not viable:
        return None
    _, best_id = min(viable, key=lambda item: (-item[0], item[1]))
    return best_id


def evaluate_energy_route(
    current: EnergyNode,
    target: Vec3,
    candidates: Sequence[EnergyNode],
    wind: Vec3 = Vec3(0.0, 0.0, 0.0),
    cfg: EnergyRouterConfig = EnergyRouterConfig(),
) -> RouteDecision:
    """Evaluate current node route feasibility and select relay handoff if needed."""
    return_cost = estimate_leg_energy_wh(current.position, current.home, wind, cfg)
    target_cost = estimate_leg_energy_wh(current.position, target, wind, cfg)
    margin = remaining_wh_margin(current, target, wind, cfg)
    if should_trigger_rth(current, wind, cfg):
        handoff = select_handoff_candidate(current, target, candidates, wind, cfg)
        return RouteDecision(True, return_cost, target_cost, margin, handoff, "rth_threshold_reached")
    if margin < 0.0:
        handoff = select_handoff_candidate(current, target, candidates, wind, cfg)
        return RouteDecision(True, return_cost, target_cost, margin, handoff, "insufficient_mission_margin")
    return RouteDecision(False, return_cost, target_cost, margin, None, "nominal")
