"""Simulation telemetry metrics and CoT-ready state snapshot exporter."""

from dataclasses import dataclass
from typing import Any, Dict, List

from swarm_net.sim import SwarmSimulation


@dataclass(frozen=True)
class TelemetrySnapshot:
    """Aggregated health and progress metrics for a swarm simulation step."""

    sim_time: float
    total_drones: int
    alive_drones: int
    dead_drones: int
    total_tasks: int
    completed_tasks: int
    completion_rate: float
    avg_battery: float
    mesh_connectivity_ratio: float
