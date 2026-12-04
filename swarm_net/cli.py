"""CLI entrypoint for running swarm-net scenarios and exporting telemetry."""

import argparse
from dataclasses import asdict
import json
from typing import Dict, List, Optional

from swarm_net.models import DroneState, Task, Vec3
from swarm_net.sim import SwarmSimulation
from swarm_net.telemetry import compute_telemetry, export_cot_events


def build_scenario(name: str) -> SwarmSimulation:
    """Create a SwarmSimulation for a named built-in scenario."""
    if name == "default":
        drones: Dict[str, DroneState] = {
            "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
            "d2": DroneState("d2", Vec3(20.0, 0.0, 10.0)),
        }
        tasks: Dict[str, Task] = {
            "t1": Task("t1", Vec3(50.0, 0.0, 10.0), priority=1),
            "t2": Task("t2", Vec3(0.0, 50.0, 10.0), priority=2),
        }
        return SwarmSimulation(drones=drones, tasks=tasks)
    if name == "grid":
        drones = {
            f"d{i}": DroneState(f"d{i}", Vec3(float(i * 15), 0.0, 10.0))
            for i in range(4)
        }
        tasks = {
            f"t{i}": Task(f"t{i}", Vec3(float(i * 15), 40.0, 10.0), priority=1)
            for i in range(4)
        }
        return SwarmSimulation(drones=drones, tasks=tasks)
    raise ValueError(f"Unknown scenario: {name}")
