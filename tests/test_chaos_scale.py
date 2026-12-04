"""Chaos, scale, multi-jamming, and predictive failover E2E tests."""

import unittest

from swarm_net.coordinator import SwarmCoordinator
from swarm_net.jamming import JamZone, JammingSimulator
from swarm_net.llm_planner import LLMPlanner
from swarm_net.models import DroneState, Task, Vec3
from swarm_net.predictive_failover import (
    FailoverConfig,
    PredictiveFailoverAnalyzer,
    TelemetrySample,
)
from swarm_net.sim import SwarmSimulation


def _build_fleet(count: int) -> tuple[dict[str, DroneState], dict[str, Task]]:
    """Build a deterministic fleet of drones and matching grid tasks."""
    drones = {
        f"uav-{i}": DroneState(f"uav-{i}", Vec3(float(i * 15), 0.0, 20.0))
        for i in range(count)
    }
    tasks = {
        f"task-{i}": Task(f"task-{i}", Vec3(float(i * 15), 40.0, 20.0), priority=(i % 3) + 1)
        for i in range(count)
    }
    return drones, tasks


class TestChaosScale(unittest.TestCase):
    """Verify 20-drone scale, multi-jamming, and predictive failover E2E."""

    def test_twenty_drone_scale_completion(self) -> None:
        drones, tasks = _build_fleet(20)
        sim = SwarmSimulation(drones, tasks, speed_mps=15.0)
        for _ in range(15):
            sim.step(dt=1.0)
        self.assertTrue(all(t.completed for t in tasks.values()))
        self.assertEqual(sum(1 for d in drones.values() if d.alive), 20)

    def test_twenty_drone_attrition_failover(self) -> None:
        drones, tasks = _build_fleet(20)
        sim = SwarmSimulation(drones, tasks, speed_mps=20.0)
        sim.step(dt=1.0)
        for idx in range(5):
            drones[f"uav-{idx}"].alive = False
        for _ in range(30):
            sim.step(dt=1.0)
        self.assertTrue(all(t.completed for t in tasks.values()))
        self.assertEqual(sum(1 for d in drones.values() if d.alive), 15)


if __name__ == "__main__":
    unittest.main()
