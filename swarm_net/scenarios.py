"""Prebuilt multi-drone scenario runners for swarm-net."""

from dataclasses import dataclass
from typing import Dict

from swarm_net.jamming import JamZone, JammingSimulator
from swarm_net.models import DroneState, Task, Vec3
from swarm_net.sim import SwarmSimulation


@dataclass(frozen=True)
class ScenarioResult:
    """Summary metrics produced by a completed scenario run."""

    name: str
    steps: int
    completed_tasks: int
    total_tasks: int
    alive_drones: int


def _build_drones(count: int, spacing: float = 20.0) -> Dict[str, DroneState]:
    return {
        f"drone-{i}": DroneState(f"drone-{i}", Vec3(i * spacing, 0.0, 50.0))
        for i in range(count)
    }


def _run_until_done(sim: SwarmSimulation, max_steps: int) -> int:
    steps = 0
    while steps < max_steps and not all(t.completed for t in sim.tasks.values()):
        sim.step(dt=1.0)
        steps += 1
    return steps
