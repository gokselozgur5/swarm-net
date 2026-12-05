"""Multi-item combinatorial task bundle auction with travel and battery costs."""

from __future__ import annotations

from dataclasses import dataclass
import math

from swarm_net.models import Vec3


def _require_non_neg(name: str, value: float) -> None:
    if not math.isfinite(value) or value < 0.0:
        raise ValueError(f"{name} must be finite and >= 0")


@dataclass(frozen=True)
class AuctionConfig:
    """Cost weights and feasibility limits for combinatorial bundle auctions."""

    travel_cost_weight: float = 1.0
    battery_penalty_weight: float = 25.0
    min_reserve_battery: float = 15.0
    energy_per_meter: float = 0.05
    max_bundle_size: int = 3

    def __post_init__(self) -> None:
        _require_non_neg("travel_cost_weight", self.travel_cost_weight)
        _require_non_neg("battery_penalty_weight", self.battery_penalty_weight)
        _require_non_neg("energy_per_meter", self.energy_per_meter)
        _require_non_neg("min_reserve_battery", self.min_reserve_battery)
        if self.min_reserve_battery >= 100.0:
            raise ValueError("min_reserve_battery must be < 100.0")
        if self.max_bundle_size < 1:
            raise ValueError("max_bundle_size must be >= 1")
