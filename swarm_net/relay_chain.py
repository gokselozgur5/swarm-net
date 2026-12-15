"""Multi-hop airborne RF relay chain positioning."""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class Point3D:
    """3D coordinate in meters (x, y, z)."""

    x: float
    y: float
    z: float


@dataclass(frozen=True)
class ChainConfig:
    """Configuration for multi-hop RF relay chain planning."""

    max_hop_range_m: float = 1500.0
    min_altitude_m: float = 50.0
    tx_power_dbm: float = 20.0
    path_loss_exp: float = 2.2
    rx_sensitivity_dbm: float = -85.0


@dataclass(frozen=True)
class RelayPlan:
    """Planned relay chain positions and link quality metrics."""

    relays: list[Point3D]
    hop_distances_m: list[float]
    min_margin_db: float
    is_feasible: bool


def distance_3d(a: Point3D, b: Point3D) -> float:
    """Return Euclidean distance in meters between two 3D points."""
    if not all(math.isfinite(v) for v in (a.x, a.y, a.z, b.x, b.y, b.z)):
        raise ValueError("point components must be finite")
    return math.sqrt((b.x - a.x) ** 2 + (b.y - a.y) ** 2 + (b.z - a.z) ** 2)


def required_relays(total_distance_m: float, max_hop_range_m: float) -> int:
    """Return minimum number of intermediate relay nodes needed."""
    if not (math.isfinite(total_distance_m) and math.isfinite(max_hop_range_m)):
        raise ValueError("distances must be finite")
    if max_hop_range_m <= 0:
        raise ValueError("max_hop_range_m must be positive")
    if total_distance_m <= max_hop_range_m:
        return 0
    ratio = total_distance_m / max_hop_range_m
    whole = math.floor(ratio)
    if whole < ratio <= whole + 1e-9:
        ratio = whole
    return math.ceil(ratio) - 1


def hop_margin_db(distance_m: float, cfg: ChainConfig) -> float:
    """Compute RF link margin in dB for a single hop."""
    if not math.isfinite(distance_m):
        raise ValueError("distance_m must be finite")
    if not math.isfinite(cfg.path_loss_exp):
        raise ValueError("path_loss_exp must be finite")
    if distance_m < 1.0:
        raise ValueError("distance_m must be at least 1")
    d = max(distance_m, 1.0)
    path_loss_db = 40.0 + 10.0 * cfg.path_loss_exp * math.log10(d)
    if not math.isfinite(cfg.tx_power_dbm):
        raise ValueError("tx_power_dbm must be finite")
    rx_power_dbm = cfg.tx_power_dbm - path_loss_db
    if not math.isfinite(cfg.rx_sensitivity_dbm):
        raise ValueError("rx_sensitivity_dbm must be finite")
    return rx_power_dbm - cfg.rx_sensitivity_dbm


def _effective_hop_range_m(cfg: ChainConfig) -> float:
    """Return per-hop distance limit satisfying both range and 0 dB margin."""
    budget_db = cfg.tx_power_dbm - cfg.rx_sensitivity_dbm - 40.0
    if budget_db < 0.0:
        return 0.0
    if cfg.path_loss_exp <= 0.0:
        return cfg.max_hop_range_m
    exponent = budget_db / (10.0 * cfg.path_loss_exp)
    if exponent > 308.0:
        return cfg.max_hop_range_m
    max_budget_range_m = 10.0**exponent
    return min(cfg.max_hop_range_m, max_budget_range_m)


def _build_plan(
    source: Point3D,
    target: Point3D,
    config: ChainConfig,
    n_relays: int,
) -> RelayPlan:
    segments = n_relays + 1
    relays = [
        Point3D(
            x=source.x + (i / segments) * (target.x - source.x),
            y=source.y + (i / segments) * (target.y - source.y),
            z=max(
                source.z + (i / segments) * (target.z - source.z),
                config.min_altitude_m,
            ),
        )
        for i in range(1, segments)
    ]
    chain = [source, *relays, target]
    hop_dists = [distance_3d(chain[i], chain[i + 1]) for i in range(len(chain) - 1)]
    margins = [hop_margin_db(d, config) for d in hop_dists]
    min_margin = min(margins) if margins else 0.0
    feasible = all(d <= config.max_hop_range_m for d in hop_dists) and min_margin >= 0.0
    return RelayPlan(
        relays=relays,
        hop_distances_m=hop_dists,
        min_margin_db=min_margin,
        is_feasible=feasible,
    )


def plan_relay_chain(
    source: Point3D,
    target: Point3D,
    cfg: ChainConfig | None = None,
) -> RelayPlan:
    """Place intermediate airborne relays evenly along source-to-target."""
    config = cfg or ChainConfig()
    if not all(
        math.isfinite(value)
        for value in (
            config.max_hop_range_m,
            config.min_altitude_m,
            config.tx_power_dbm,
            config.path_loss_exp,
            config.rx_sensitivity_dbm,
        )
    ):
        raise ValueError("chain config fields must be finite")
    total_dist = distance_3d(source, target)
    if not math.isfinite(total_dist):
        raise ValueError("source and target coordinates must be finite")
    effective_range = _effective_hop_range_m(config)
    if effective_range <= 0.0:
        n_relays = required_relays(total_dist, config.max_hop_range_m)
        return _build_plan(source, target, config, n_relays)
    n_relays = required_relays(total_dist, effective_range)
    plan = _build_plan(source, target, config, n_relays)
    max_dz = max(
        0.0,
        config.min_altitude_m - source.z,
        config.min_altitude_m - target.z,
    )
    if not plan.is_feasible and max_dz < effective_range:
        while not plan.is_feasible:
            n_relays += 1
            plan = _build_plan(source, target, config, n_relays)
    return plan
