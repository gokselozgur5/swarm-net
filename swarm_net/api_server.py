"""Stdlib HTTP REST API server for swarm mission planning and control."""

from http.server import BaseHTTPRequestHandler, HTTPServer
import json
from typing import Any

from swarm_net.llm_planner import LLMPlanner
from swarm_net.models import DroneState, Task, Vec3
from swarm_net.sim import SwarmSimulation


class SwarmAPIState:
    """Holds active simulation, planner, and vision detections."""

    def __init__(
        self,
        sim: SwarmSimulation | None = None,
        planner: LLMPlanner | None = None,
    ) -> None:
        self.sim = sim or SwarmSimulation(drones={}, tasks={})
        self.planner = planner or LLMPlanner()
        self.detections: list[dict[str, Any]] = []

    def get_state(self) -> dict[str, Any]:
        """Return JSON-serializable snapshot of swarm state."""
        return {
            "sim_time": self.sim.sim_time,
            "drones": {
                did: {
                    "x": d.position.x,
                    "y": d.position.y,
                    "z": d.position.z,
                    "battery": d.battery,
                    "alive": d.alive,
                    "active_task_id": d.active_task_id,
                }
                for did, d in self.sim.drones.items()
            },
            "tasks": {
                tid: {"completed": t.completed, "priority": t.priority}
                for tid, t in self.sim.tasks.items()
            },
            "detections_count": len(self.detections),
        }
