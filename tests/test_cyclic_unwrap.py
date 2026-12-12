"""Self-referential containers must not hang the simulation loop."""

import signal
import unittest

from swarm_net.geofence import GeofenceManager
from swarm_net.mesh import MeshNetwork
from swarm_net.models import DroneState, Vec3
from swarm_net.sim import SwarmSimulation


def _bounded(call):
    """Stop the call if it is still running after one second."""

    def expire(signum, frame):
        raise TimeoutError("cyclic unwrap hung")

    previous = signal.signal(signal.SIGALRM, expire)
    signal.setitimer(signal.ITIMER_REAL, 1.0)
    try:
        return call()
    finally:
        signal.setitimer(signal.ITIMER_REAL, 0.0)
        signal.signal(signal.SIGALRM, previous)


def _cycle():
    box = []
    box.append(box)
    return box


class TestCyclicUnwrap(unittest.TestCase):
    def test_step_returns_on_cyclic_drones(self) -> None:
        box = _cycle()
        sim = SwarmSimulation(box, {})

        def invoke() -> None:
            with self.assertRaises(ValueError):
                sim.step(0.1)

        _bounded(invoke)
        self.assertEqual(len(box), 1)

    def test_discover_neighbors_returns_on_cyclic_jam(self) -> None:
        box = _cycle()
        mesh = MeshNetwork()
        mesh.jammed_nodes = box

        def invoke() -> None:
            mesh.discover_neighbors({"a": DroneState("a", Vec3(0.0, 0.0, 0.0))})

        _bounded(invoke)
        self.assertEqual(len(box), 1)

    def test_geofence_returns_on_cyclic_zones(self) -> None:
        box = _cycle()
        fence = GeofenceManager(zones=box)
        _bounded(lambda: fence.is_safe(Vec3(0.0, 0.0, 0.0)))
        self.assertEqual(len(box), 1)
