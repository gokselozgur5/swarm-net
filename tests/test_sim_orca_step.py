"""Head-on live step must keep a one-meter gap."""

import unittest

from swarm_net.models import DroneState, Task, Vec3
from swarm_net.sim import SwarmSimulation


class TestSimOrcaStep(unittest.TestCase):
    """Two drones flying at each other must not share a point."""

    def test_head_on_pair_at_two_meters_per_second_keeps_a_gap(self) -> None:
        east_task = Task("go-east", Vec3(8.0, 0.0, 10.0))
        west_task = Task("go-west", Vec3(0.0, 0.0, 10.0))
        drones = {
            "east": DroneState("east", Vec3(0.0, 0.0, 10.0)),
            "west": DroneState("west", Vec3(8.0, 0.0, 10.0)),
        }
        tasks = {"go-east": east_task, "go-west": west_task}
        sim = SwarmSimulation(drones, tasks, speed_mps=2.0)
        sim.mesh.pending_mission = {"east": east_task, "west": west_task}
        gaps = []
        for _ in range(16):
            sim.step(dt=1.0)
            gaps.append(drones["east"].position.distance_to(drones["west"].position))
        self.assertGreaterEqual(min(gaps), 1.0)
        self.assertLess(gaps[0], 8.0)
        self.assertFalse(east_task.completed)
        self.assertFalse(west_task.completed)
