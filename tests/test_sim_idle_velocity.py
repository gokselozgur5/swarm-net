"""An idle tick must report zero velocity after arrival."""

import unittest

from swarm_net.models import DroneState, Task, Vec3
from swarm_net.sim import SwarmSimulation


class TestIdleVelocity(unittest.TestCase):
    """A positive tick with no displacement clears the stored velocity."""

    def test_idle_tick_reports_zero_velocity(self) -> None:
        task = Task("go", Vec3(4.0, 0.0, 0.0))
        drone = DroneState("a", Vec3(0.0, 0.0, 0.0))
        sim = SwarmSimulation({"a": drone}, {"go": task}, speed_mps=2.0)
        sim.mesh.pending_mission = {"a": task}

        sim.step(dt=1.0)
        self.assertEqual(drone.position.x, 2.0)
        self.assertEqual(drone.active_task_id, "go")
        self.assertEqual(drone.velocity.x, 2.0)

        sim.step(dt=1.0)
        self.assertEqual(drone.position.x, 4.0)
        self.assertIsNone(drone.active_task_id)
        self.assertEqual(drone.velocity.x, 0.0)

        sim.step(dt=1.0)
        self.assertEqual(drone.position.x, 4.0)
        self.assertIsNone(drone.active_task_id)
        self.assertEqual(drone.velocity.x, 0.0)

        position = drone.position
        velocity = drone.velocity
        sim.step(dt=0.0)
        self.assertIs(drone.position, position)
        self.assertIs(drone.velocity, velocity)
