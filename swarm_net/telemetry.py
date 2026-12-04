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


def compute_telemetry(sim: SwarmSimulation) -> TelemetrySnapshot:
    """Compute aggregated telemetry metrics from the current simulation state."""
    drones = list(sim.drones.values())
    tasks = list(sim.tasks.values())
    total_drones = len(drones)
    alive = [d for d in drones if d.alive]
    alive_count = len(alive)
    total_tasks = len(tasks)
    completed_tasks = sum(1 for t in tasks if t.completed)
    completion_rate = completed_tasks / total_tasks if total_tasks > 0 else 0.0
    avg_battery = sum(d.battery for d in alive) / alive_count if alive_count > 0 else 0.0
    connected = sum(1 for d in alive if len(d.neighbors) > 0)
    mesh_ratio = connected / alive_count if alive_count > 0 else 0.0
    return TelemetrySnapshot(
        sim_time=sim.sim_time,
        total_drones=total_drones,
        alive_drones=alive_count,
        dead_drones=total_drones - alive_count,
        total_tasks=total_tasks,
        completed_tasks=completed_tasks,
        completion_rate=round(completion_rate, 4),
        avg_battery=round(avg_battery, 2),
        mesh_connectivity_ratio=round(mesh_ratio, 4),
    )
