"""Simulation telemetry metrics and CoT-ready state snapshot exporter."""

from dataclasses import dataclass
from typing import Any, Dict, List

from swarm_net.metrics import compute_energy_kpis
from swarm_net.models import _opened_number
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
    alive = [d for d in drones if d.is_alive()]
    alive_count = len(alive)
    total_tasks = len(tasks)
    completed_tasks = sum(1 for t in tasks if _opened_number(t.completed) is True)
    completion_rate = completed_tasks / total_tasks if total_tasks > 0 else 0.0
    avg_battery, _ = compute_energy_kpis(alive)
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


def export_cot_events(sim: SwarmSimulation) -> List[Dict[str, Any]]:
    """Export alive drones as Cursor-on-Target (CoT) ready event payloads."""
    events: List[Dict[str, Any]] = []
    for drone in sim.drones.values():
        if not drone.is_alive():
            continue
        charge = drone.charge()
        events.append(
            {
                "uid": drone.drone_id,
                "type": "a-f-A-M-F-Q",
                "how": "m-g",
                "sim_time": sim.sim_time,
                "point": {
                    "x": round(drone.position.x, 3),
                    "y": round(drone.position.y, 3),
                    "z": round(drone.position.z, 3),
                },
                "detail": {
                    "battery": round(charge, 2) if charge is not None else None,
                    "active_task_id": drone.active_task_id,
                    "neighbor_count": len(drone.neighbors),
                },
            }
        )
    return events
