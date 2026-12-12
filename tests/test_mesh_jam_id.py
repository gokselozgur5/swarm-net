"""Regression tests for MeshNetwork.discover_neighbors jamming by drone_id."""

import unittest

from swarm_net.mesh import MeshNetwork
from swarm_net.models import DroneState, Task, Vec3
from swarm_net.sim import SwarmSimulation
from swarm_net.telemetry import compute_telemetry


class TestMeshJamByDroneId(unittest.TestCase):
    """Verify discover_neighbors honours jam(drone_id) when map keys differ."""

    def test_discover_neighbors_jams_by_drone_id_and_stores_drone_ids(self) -> None:
        drones = {
            "alpha": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
            "beta": DroneState("d2", Vec3(30.0, 0.0, 10.0)),
        }
        mesh = MeshNetwork()
        mesh.jam("d1")
        mesh.discover_neighbors(drones)

        self.assertEqual(drones["alpha"].neighbors, set())
        self.assertEqual(drones["beta"].neighbors, set())

        mesh.clear_jam("d1")
        mesh.discover_neighbors(drones)
        self.assertEqual(drones["alpha"].neighbors, {"d2"})
        self.assertEqual(drones["beta"].neighbors, {"d1"})

    def test_simulation_telemetry_reports_zero_connectivity_when_jammed(self) -> None:
        drones = {
            "alpha": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
            "beta": DroneState("d2", Vec3(30.0, 0.0, 10.0)),
        }
        tasks = {"go": Task("go", Vec3(-40.0, 0.0, 10.0))}
        sim = SwarmSimulation(drones, tasks)
        sim.mesh.jam("d1")
        sim.step(1.0)

        self.assertEqual(drones["alpha"].neighbors, set())
        self.assertEqual(drones["beta"].neighbors, set())
        self.assertEqual(compute_telemetry(sim).mesh_connectivity_ratio, 0.0)

    def test_nan_comm_range_raises_and_finite_range_links(self) -> None:
        drones = {
            "a": DroneState("a", Vec3(0.0, 0.0, 0.0)),
            "b": DroneState("b", Vec3(10.0, 0.0, 0.0)),
        }
        mesh = MeshNetwork(comm_range=120.0, packet_loss=0.0)
        mesh.discover_neighbors(drones)
        self.assertEqual(drones["a"].neighbors, {"b"})
        self.assertEqual(drones["b"].neighbors, {"a"})

        blocked = {
            "a": DroneState("a", Vec3(0.0, 0.0, 0.0)),
            "b": DroneState("b", Vec3(10.0, 0.0, 0.0)),
        }
        nan_mesh = MeshNetwork(comm_range=float("nan"), packet_loss=0.0)
        with self.assertRaises(ValueError):
            nan_mesh.discover_neighbors(blocked)

    def test_nan_packet_loss_raises_and_zero_loss_links(self) -> None:
        drones = {
            "a": DroneState("a", Vec3(0.0, 0.0, 0.0)),
            "b": DroneState("b", Vec3(10.0, 0.0, 0.0)),
        }
        mesh = MeshNetwork(comm_range=120.0, packet_loss=0.0, seed=1)
        mesh.discover_neighbors(drones)
        self.assertEqual(drones["a"].neighbors, {"b"})
        self.assertEqual(drones["b"].neighbors, {"a"})

        blocked = {
            "a": DroneState("a", Vec3(0.0, 0.0, 0.0)),
            "b": DroneState("b", Vec3(10.0, 0.0, 0.0)),
        }
        nan_mesh = MeshNetwork(comm_range=120.0, packet_loss=float("nan"), seed=1)
        with self.assertRaises(ValueError):
            nan_mesh.discover_neighbors(blocked)


if __name__ == "__main__":
    unittest.main()
