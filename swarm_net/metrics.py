"""Swarm KPI metrics: formation error, link uptime, energy, and collision margin."""

from dataclasses import dataclass
import math
from statistics import mean
import sys
from typing import Mapping, Sequence

from swarm_net.models import DroneState, Vec3


@dataclass(frozen=True)
class SwarmKPIReport:
    """Aggregated swarm performance and safety KPIs."""

    formation_error_m: float
    link_uptime_ratio: float
    mean_battery_pct: float
    min_battery_pct: float
    min_separation_m: float
    collision_margin_m: float
    excluded_position_count: int = 0


def compute_formation_error(
    positions: Mapping[str, Vec3],
    targets: Mapping[str, Vec3],
) -> float:
    """Return mean Euclidean position error (meters) across matched drones."""
    matched = [
        positions[drone_id].distance_to(target)
        for drone_id, target in targets.items()
        if drone_id in positions and positions[drone_id].is_finite() and target.is_finite()
    ]
    if not matched:
        return 0.0
    mean = sum(matched) / len(matched)
    if min(matched) == max(matched):
        mean = min(matched)
    return mean


def compute_link_uptime(samples: Sequence[bool]) -> float:
    """Return ratio of connected samples in [0.0, 1.0]."""
    if not samples:
        return 0.0
    return sum(1 for up in samples if up) / len(samples)


def _observation_value(value: object) -> object:
    if isinstance(value, (list, tuple, set, frozenset)):
        seen: set[int] = set()
        while isinstance(value, (list, tuple, set, frozenset)) and len(value) == 1:
            if id(value) in seen:
                return None
            seen.add(id(value))
            value = next(iter(value))
    return value


def compute_energy_kpis(drones: Sequence[DroneState]) -> tuple[float, float]:
    """Summarize finite battery readings from active observations, skipping unavailable values."""
    readings = []
    for row in drones:
        if _observation_value(row.alive) is not True:
            continue
        value = _observation_value(row.battery)
        if isinstance(value, (int, float)) and not isinstance(value, bool):
            if -sys.float_info.max <= value <= sys.float_info.max:
                readings.append(float(value))
    if not readings:
        return (0.0, 0.0)
    total = sum(readings)
    average = total / len(readings) if abs(total) <= sys.float_info.max else mean(readings)
    if min(readings) == max(readings):
        average = min(readings)
    return (average, min(readings))


def compute_collision_margin(
    drones: Sequence[DroneState],
    safe_radius_m: float = 2.0,
) -> tuple[float, float]:
    """Return (min_separation_m, collision_margin_m) for alive drones."""
    positions = [d.position for d in drones if _observation_value(d.alive) is True and d.position_is_finite()]
    return _collision_margin(positions, safe_radius_m)


def _collision_margin(positions: Sequence[Vec3], safe_radius_m: float) -> tuple[float, float]:
    if not math.isfinite(safe_radius_m) or safe_radius_m < 0.0:
        raise ValueError("safe_radius_m must be finite and non-negative")
    if len(positions) < 2:
        return (float("inf"), float("inf"))
    min_dist = min(
        positions[i].distance_to(positions[j])
        for i in range(len(positions))
        for j in range(i + 1, len(positions))
    )
    return (min_dist, min_dist - safe_radius_m)


def compute_swarm_kpis(
    drones: Sequence[DroneState],
    targets: Mapping[str, Vec3],
    link_samples: Sequence[bool],
    safe_radius_m: float = 2.0,
) -> SwarmKPIReport:
    """Compute all swarm KPIs into a single immutable report."""
    active = [d for d in drones if _observation_value(d.alive) is True]
    located = [d for d in active if d.position_is_finite()]
    positions = {d.drone_id: d.position for d in located}
    formation_err = compute_formation_error(positions, targets)
    uptime = compute_link_uptime(link_samples)
    mean_bat, min_bat = compute_energy_kpis(drones)
    min_sep, margin = _collision_margin([d.position for d in located], safe_radius_m)
    return SwarmKPIReport(
        formation_error_m=formation_err,
        link_uptime_ratio=uptime,
        mean_battery_pct=mean_bat,
        min_battery_pct=min_bat,
        min_separation_m=min_sep,
        collision_margin_m=margin,
        excluded_position_count=len(active) - len(located),
    )
