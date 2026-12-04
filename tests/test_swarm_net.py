"""Unit and failover simulation tests for swarm-net."""

import unittest

from swarm_net.coordinator import SwarmCoordinator
from swarm_net.mesh import MeshNetwork
from swarm_net.models import DroneState, Task, Vec3
from swarm_net.sim import SwarmSimulation


class TestSwarmNet(unittest.TestCase):
    """Verify mesh discovery, auction allocation, and drone failover."""

    def test_mesh_discovery_and_jamming(self) -> None:
        drones = {
            "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
            "d2": DroneState("d2", Vec3(50.0, 0.0, 10.0)),
            "d3": DroneState("d3", Vec3(500.0, 0.0, 10.0)),
        }
        mesh = MeshNetwork(comm_range=100.0, packet_loss=0.0)
        mesh.discover_neighbors(drones)
        self.assertEqual(drones["d1"].neighbors, {"d2"})
        self.assertEqual(drones["d3"].neighbors, set())
        mesh.jam("d2")
        mesh.discover_neighbors(drones)
        self.assertEqual(drones["d1"].neighbors, set())

    def test_auction_and_failover_recovery(self) -> None:
        drones = {
            "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
            "d2": DroneState("d2", Vec3(20.0, 0.0, 10.0)),
        }
        tasks = {
            "t1": Task("t1", Vec3(5.0, 0.0, 10.0), priority=2),
            "t2": Task("t2", Vec3(40.0, 0.0, 10.0), priority=1),
        }
        sim = SwarmSimulation(drones, tasks, speed_mps=10.0)
        sim.step(dt=1.0)
        drones["d2"].alive = False
        for _ in range(10):
            sim.step(dt=1.0)
        self.assertTrue(all(t.completed for t in tasks.values()))


if __name__ == "__main__":
    unittest.main()
