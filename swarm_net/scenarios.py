"""Prebuilt multi-drone scenario runners for swarm-net."""

from dataclasses import dataclass
import math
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


def run_area_search(
    drone_count: int = 3,
    grid_size: int = 2,
    spacing: float = 40.0,
    max_steps: int = 60,
) -> ScenarioResult:
    """Run a grid-based area search scenario and return completion metrics."""
    drones = _build_drones(drone_count)
    tasks = {
        f"cell-{r}-{c}": Task(
            f"cell-{r}-{c}",
            Vec3(c * spacing, r * spacing, 50.0),
        )
        for r in range(grid_size)
        for c in range(grid_size)
    }
    sim = SwarmSimulation(drones, tasks, speed_mps=20.0)
    steps = _run_until_done(sim, max_steps)
    return ScenarioResult(
        name="area_search",
        steps=steps,
        completed_tasks=sum(1 for t in tasks.values() if t.completed),
        total_tasks=len(tasks),
        alive_drones=sum(1 for d in drones.values() if d.alive),
    )


def run_jamming_failover(max_steps: int = 80) -> ScenarioResult:
    """Run a jamming failover scenario where a jammed drone goes offline."""
    drones = _build_drones(3)
    tasks = {
        f"relay-{i}": Task(f"relay-{i}", Vec3(60.0 + i * 30.0, 20.0, 50.0))
        for i in range(3)
    }
    jammer = JammingSimulator(
        [JamZone("jam-0", Vec3(60.0, 20.0, 50.0), radius=45.0, peak_loss=0.9)]
    )
    sim = SwarmSimulation(drones, tasks, speed_mps=15.0)
    steps = 0
    if max_steps > 0:
        sim.step(dt=1.0)
        if jammer.link_loss(drones["drone-0"].position, tasks["relay-0"].target) > 0.0:
            drones["drone-0"].alive = False
        steps = 1 + _run_until_done(sim, max_steps - 1)
    return ScenarioResult(
        name="jamming_failover",
        steps=steps,
        completed_tasks=sum(1 for t in tasks.values() if t.completed),
        total_tasks=len(tasks),
        alive_drones=sum(1 for d in drones.values() if d.alive),
    )


def run_dynamic_formation(
    drone_count: int = 4,
    radius: float = 50.0,
    max_steps: int = 60,
) -> ScenarioResult:
    """Move drones into a symmetric formation around the origin."""
    drones = _build_drones(drone_count)
    slots = [
        Vec3(
            radius * math.cos(2.0 * math.pi * i / drone_count),
            radius * math.sin(2.0 * math.pi * i / drone_count),
            50.0,
        )
        for i in range(drone_count)
    ]
    tasks = {
        f"slot-{i}": Task(f"slot-{i}", slots[i])
        for i in range(drone_count)
    }
    sim = SwarmSimulation(drones, tasks, speed_mps=20.0)
    steps = _run_until_done(sim, max_steps)
    return ScenarioResult(
        name="dynamic_formation",
        steps=steps,
        completed_tasks=sum(1 for t in tasks.values() if t.completed),
        total_tasks=len(tasks),
        alive_drones=sum(1 for d in drones.values() if d.alive),
    )
