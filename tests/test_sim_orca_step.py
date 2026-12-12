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

    def test_one_two_second_tick_keeps_the_head_on_gap(self) -> None:
        def scene():
            east_task = Task("go-east", Vec3(8.0, 0.0, 10.0))
            west_task = Task("go-west", Vec3(0.0, 0.0, 10.0))
            drones = {
                "east": DroneState("east", Vec3(0.0, 0.0, 10.0)),
                "west": DroneState("west", Vec3(8.0, 0.0, 10.0)),
            }
            tasks = {"go-east": east_task, "go-west": west_task}
            sim = SwarmSimulation(drones, tasks, speed_mps=2.0)
            sim.mesh.pending_mission = {"east": east_task, "west": west_task}
            return sim, drones, east_task, west_task

        def gap_holds(drones, east_task, west_task) -> None:
            self.assertEqual(drones["east"].position.x, 3.0)
            self.assertEqual(drones["west"].position.x, 5.0)
            separation = drones["east"].position.distance_to(drones["west"].position)
            self.assertEqual(separation, 2.0)
            self.assertFalse(east_task.completed)
            self.assertFalse(west_task.completed)

        sim, drones, east_task, west_task = scene()
        sim.step(dt=1.0)
        sim.step(dt=1.0)
        gap_holds(drones, east_task, west_task)

        sim, drones, east_task, west_task = scene()
        sim.step(dt=2.0)
        gap_holds(drones, east_task, west_task)

    def test_zero_duration_tick_does_not_change_the_next_move(self) -> None:
        """A zero-duration tick must leave the next one-second move unchanged."""

        def scene():
            first_task = Task("go-first", Vec3(20.0, 0.0, 10.0))
            second_task = Task("go-second", Vec3(24.0, 0.0, 10.0))
            drones = {
                "first": DroneState("first", Vec3(0.0, 0.0, 10.0)),
                "second": DroneState("second", Vec3(4.0, 0.0, 10.0)),
            }
            tasks = {"go-first": first_task, "go-second": second_task}
            sim = SwarmSimulation(drones, tasks, speed_mps=2.0)
            sim.mesh.pending_mission = {"first": first_task, "second": second_task}
            return sim, drones, first_task

        sim, drones, first_task = scene()
        sim.step(dt=1.0)
        sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 2.0)
        self.assertEqual(drones["first"].position.x, 3.0)

        sim, drones, first_task = scene()
        sim.step(dt=1.0)
        drone = drones["first"]
        position = drone.position
        velocity = drone.velocity
        battery = drone.battery
        completed = first_task.completed
        sim.step(dt=0.0)
        self.assertIs(drone.position, position)
        self.assertIs(drone.velocity, velocity)
        self.assertIs(drone.battery, battery)
        self.assertIs(first_task.completed, completed)
        sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 2.0)
        self.assertEqual(drones["first"].position.x, 3.0)

    def test_live_idle_body_keeps_a_gap(self) -> None:
        """A live idle body stays put and stays at least one meter from the mover."""

        def scene():
            task = Task("go-east", Vec3(8.0, 0.0, 10.0))
            drones = {
                "mover": DroneState("mover", Vec3(0.0, 0.0, 10.0)),
                "idle": DroneState("idle", Vec3(4.0, 0.0, 10.0)),
            }
            sim = SwarmSimulation(drones, {"go-east": task}, speed_mps=2.0)
            sim.mesh.pending_mission = {"mover": task}
            return sim, drones

        def gap_holds(drones, *, at_one_second: bool) -> None:
            mover = drones["mover"]
            idle = drones["idle"]
            separation = mover.position.distance_to(idle.position)
            self.assertGreaterEqual(separation, 1.0)
            self.assertEqual(idle.position, Vec3(4.0, 0.0, 10.0))
            self.assertIsNone(idle.active_task_id)
            if at_one_second:
                self.assertNotEqual(mover.position.x, 4.0)

        sim, drones = scene()
        for tick in range(4):
            sim.step(dt=1.0)
            gap_holds(drones, at_one_second=tick == 0)

        sim, drones = scene()
        sim.step(dt=2.0)
        gap_holds(drones, at_one_second=False)

        sim, drones = scene()
        sim.mesh.jam("idle")
        for _ in range(4):
            sim.step(dt=1.0)
            gap_holds(drones, at_one_second=False)
