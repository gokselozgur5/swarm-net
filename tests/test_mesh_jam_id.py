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


if __name__ == "__main__":
    unittest.main()
