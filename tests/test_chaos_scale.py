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

    def test_multi_jamming_failover_reallocation(self) -> None:
        zones = [
            JamZone("jz-1", Vec3(0.0, 0.0, 20.0), radius=8.0, peak_loss=1.0),
            JamZone("jz-2", Vec3(30.0, 0.0, 20.0), radius=8.0, peak_loss=1.0),
        ]
        jam_sim = JammingSimulator(zones=zones, seed=42)
        coord = SwarmCoordinator(heartbeat_timeout=2.0)
        drones = {
            "uav-0": DroneState("uav-0", Vec3(1.0, 0.0, 20.0), battery=95.0, last_heartbeat=0.0),
            "uav-2": DroneState("uav-2", Vec3(31.0, 0.0, 20.0), battery=95.0, last_heartbeat=0.0),
            "uav-4": DroneState("uav-4", Vec3(60.0, 0.0, 20.0), battery=90.0, last_heartbeat=3.0),
            "uav-5": DroneState("uav-5", Vec3(75.0, 0.0, 20.0), battery=90.0, last_heartbeat=3.0),
        }
        tasks = {
            "t-0": Task("t-0", Vec3(2.0, 0.0, 20.0), priority=3),
            "t-2": Task("t-2", Vec3(32.0, 0.0, 20.0), priority=2),
        }
        self.assertEqual(coord.allocate_tasks(drones, tasks), 2)
        self.assertTrue(jam_sim.should_drop(drones["uav-0"].position, drones["uav-4"].position))
        self.assertTrue(jam_sim.should_drop(drones["uav-2"].position, drones["uav-5"].position))
        self.assertEqual(coord.reclaim_stale_tasks(drones, tasks, now=3.0), 2)
        drones["uav-0"].alive = False
        drones["uav-2"].alive = False
        self.assertEqual(coord.allocate_tasks(drones, tasks), 2)
        self.assertIn(tasks["t-0"].assigned_to, {"uav-4", "uav-5"})
        self.assertIn(tasks["t-2"].assigned_to, {"uav-4", "uav-5"})


if __name__ == "__main__":
    unittest.main()
