"""Unit tests for simulation telemetry metrics and CoT snapshot export."""

import unittest

from swarm_net.models import DroneState, Task, Vec3
from swarm_net.sim import SwarmSimulation
from swarm_net.telemetry import compute_telemetry, export_cot_events


class TestTelemetry(unittest.TestCase):
    """Verify telemetry aggregation and CoT serialization."""

    def test_compute_telemetry_metrics(self) -> None:
        drones = {
            "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0), battery=80.0, neighbors={"d2"}),
            "d2": DroneState("d2", Vec3(5.0, 0.0, 10.0), battery=60.0, neighbors={"d1"}),
            "d3": DroneState("d3", Vec3(99.0, 0.0, 10.0), battery=0.0, alive=False),
        }
        tasks = {
            "t1": Task("t1", Vec3(10.0, 0.0, 10.0), completed=True),
            "t2": Task("t2", Vec3(20.0, 0.0, 10.0), completed=False),
        }
        sim = SwarmSimulation(drones=drones, tasks=tasks)
        sim.sim_time = 12.5
        snap = compute_telemetry(sim)
        self.assertEqual(snap.sim_time, 12.5)
        self.assertEqual(snap.total_drones, 3)
        self.assertEqual(snap.alive_drones, 2)
        self.assertEqual(snap.dead_drones, 1)
        self.assertEqual(snap.completion_rate, 0.5)
        self.assertEqual(snap.avg_battery, 70.0)
        self.assertEqual(snap.mesh_connectivity_ratio, 1.0)
