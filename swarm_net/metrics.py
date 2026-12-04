"""Swarm KPI metrics: formation error, link uptime, energy, and collision margin."""

from dataclasses import dataclass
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


def compute_formation_error(
    positions: Mapping[str, Vec3],
    targets: Mapping[str, Vec3],
) -> float:
    """Return mean Euclidean position error (meters) across matched drones."""
    matched = [
        positions[drone_id].distance_to(target)
        for drone_id, target in targets.items()
        if drone_id in positions
    ]
    if not matched:
        return 0.0
    return sum(matched) / len(matched)
