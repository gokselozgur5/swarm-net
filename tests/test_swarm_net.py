"""Unit and failover simulation tests for swarm-net."""

import json
import math
import unittest

import pytest

from swarm_net.coordinator import SwarmCoordinator
from swarm_net.geofence import GeofenceBounds, GeofenceManager, NoFlyBox, NoFlyCylinder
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

    def test_reclaimed_task_clears_stale_active_task_on_failed_owner(self) -> None:
        drones = {
            "uav-1": DroneState("uav-1", Vec3(0.0, 0.0, 10.0)),
            "uav-2": DroneState("uav-2", Vec3(40.0, 0.0, 10.0)),
        }
        tasks = {"t-1": Task("t-1", Vec3(10.0, 0.0, 10.0))}
        sim = SwarmSimulation(drones, tasks, speed_mps=2.0)
        sim.step(dt=1.0)
        self.assertEqual(tasks["t-1"].assigned_to, "uav-1")
        self.assertEqual(drones["uav-1"].active_task_id, "t-1")

        drones["uav-1"].alive = False
        sim.step(dt=1.0)
        self.assertEqual(tasks["t-1"].assigned_to, "uav-2")
        holders = [d.drone_id for d in drones.values() if d.active_task_id == "t-1"]
        self.assertEqual(holders, ["uav-2"])

        uav1_x_before = drones["uav-1"].position.x
        uav2_x_before = drones["uav-2"].position.x
        drones["uav-1"].alive = True
        sim.step(dt=1.0)
        self.assertEqual(drones["uav-1"].position.x, uav1_x_before)
        self.assertLess(drones["uav-2"].position.x, uav2_x_before)
        holders = [d.drone_id for d in drones.values() if d.active_task_id == "t-1"]
        self.assertEqual(holders, ["uav-2"])
        self.assertEqual(tasks["t-1"].assigned_to, "uav-2")

    def test_live_drone_stale_heartbeat_loses_task_on_step(self) -> None:
        coord = SwarmCoordinator(heartbeat_timeout=0.5)
        drones = {
            "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
            "d2": DroneState("d2", Vec3(30.0, 0.0, 10.0)),
        }
        tasks = {"t1": Task("t1", Vec3(15.0, 0.0, 10.0))}
        sim = SwarmSimulation(drones, tasks, coordinator=coord, speed_mps=2.0)
        sim.step(dt=1.0)
        assignee = tasks["t1"].assigned_to
        self.assertIsNotNone(assignee)
        self.assertFalse(tasks["t1"].completed)
        other = "d2" if assignee == "d1" else "d1"
        drones[assignee].last_heartbeat = -100.0
        drones[assignee].alive = True
        drones[assignee].battery = 5.0
        sim.step(dt=1.0)
        self.assertEqual(tasks["t1"].assigned_to, other)
        self.assertIsNone(drones[assignee].active_task_id)

    def test_jammed_live_owner_loses_task_without_heartbeat_refresh(self) -> None:
        drones = {
            "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
            "d2": DroneState("d2", Vec3(40.0, 0.0, 10.0)),
        }
        tasks = {"t1": Task("t1", Vec3(10.0, 0.0, 10.0))}
        sim = SwarmSimulation(
            drones,
            tasks,
            coordinator=SwarmCoordinator(heartbeat_timeout=1.0),
            speed_mps=2.0,
        )
        sim.step(dt=1.0)
        owner = tasks["t1"].assigned_to
        self.assertEqual(owner, "d1")
        sim.mesh.jam(owner)
        sim.step(dt=1.0)
        sim.step(dt=1.0)
        self.assertTrue(drones[owner].alive)
        self.assertEqual(tasks["t1"].assigned_to, "d2")
        self.assertGreater(
            sim.sim_time - drones[owner].last_heartbeat,
            sim.coordinator.heartbeat_timeout,
        )

    def test_rejoined_drone_leaves_reassigned_task_alone(self) -> None:
        drones = {
            "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
            "d2": DroneState("d2", Vec3(40.0, 0.0, 10.0)),
        }
        tasks = {"t1": Task("t1", Vec3(10.0, 0.0, 10.0))}
        sim = SwarmSimulation(
            drones,
            tasks,
            coordinator=SwarmCoordinator(heartbeat_timeout=1.0),
            speed_mps=2.0,
        )
        sim.step(dt=1.0)
        owner = tasks["t1"].assigned_to
        self.assertEqual(owner, "d1")
        sim.mesh.jam(owner)
        sim.step(dt=1.0)
        sim.step(dt=1.0)
        self.assertEqual(tasks["t1"].assigned_to, "d2")
        held = {k: (d.position.x, d.position.y, d.position.z) for k, d in drones.items()}
        sim.mesh.clear_jam(owner)
        sim.step(dt=1.0)
        assignee = tasks["t1"].assigned_to
        self.assertEqual(assignee, "d2")
        for drone_id, pos in held.items():
            now = drones[drone_id].position
            got = (now.x, now.y, now.z)
            if drone_id == assignee:
                self.assertNotEqual(got, pos)
            else:
                self.assertEqual(got, pos)
        holders = [d.drone_id for d in drones.values() if d.active_task_id == "t1"]
        self.assertEqual(holders, [assignee])

    def test_step_samples_stay_outside_nofly_cylinder(self) -> None:
        """Flown samples must miss a cylinder that sits on the straight segment."""
        cyl = NoFlyCylinder(
            center_x=25.0, center_y=0.0, radius=8.0, min_z=0.0, max_z=40.0
        )
        fence = GeofenceManager(zones=[cyl], safety_margin=0.0)
        drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
        tasks = {"t1": Task("t1", Vec3(100.0, 0.0, 10.0))}
        sim = SwarmSimulation(drones, tasks, speed_mps=10.0, geofence=fence)
        flown = []
        for _ in range(3):
            sim.step(dt=1.0)
            flown.append(drones["d1"].position)
        self.assertGreater(flown[-1].x, 25.0)
        for pos in flown:
            self.assertTrue(fence.is_safe(pos))

    def test_finished_pending_order_frees_the_drone_for_the_next(self) -> None:
        """A reached pending order must not keep the drone off the next task."""
        drones = {
            "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
            "d2": DroneState("d2", Vec3(10.0, 20.0, 10.0), battery=5.0),
        }
        first = Task("t1", Vec3(5.0, 0.0, 10.0))
        tasks = {"t1": first}
        sim = SwarmSimulation(drones, tasks, speed_mps=10.0)
        sim.mesh.pending_mission = {"d1": first}
        sim.step(dt=1.0)
        self.assertTrue(first.completed)
        self.assertEqual(drones["d1"].position.x, 5.0)
        nxt = Task("t2", Vec3(40.0, 0.0, 10.0))
        tasks["t2"] = nxt
        held = drones["d1"].position
        sim.step(dt=1.0)
        self.assertEqual(nxt.assigned_to, "d1")
        self.assertEqual(drones["d1"].active_task_id, "t2")
        self.assertGreater(drones["d1"].position.x, held.x)

    def test_new_order_retargets_from_the_current_position(self) -> None:
        """A pending order replaces the aim and the drone walks from where it is."""
        drones = {
            "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
            "d2": DroneState("d2", Vec3(10.0, 0.0, 10.0), battery=5.0),
        }
        first = Task("t1", Vec3(100.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"t1": first}, speed_mps=10.0)
        sim.step(dt=1.0)
        held = drones["d1"].position
        self.assertGreater(held.x, 0.0)
        nxt = Task("t2", Vec3(held.x, 80.0, 10.0))
        sim.mesh.pending_mission = {"d1": nxt}
        sim.step(dt=1.0)
        self.assertEqual(drones["d1"].active_task_id, "t2")
        self.assertEqual(nxt.assigned_to, "d1")
        self.assertIsNone(first.assigned_to)
        self.assertAlmostEqual(drones["d1"].position.x, held.x)
        self.assertGreater(drones["d1"].position.y, held.y)

    def test_isolated_order_walks_from_the_current_position(self) -> None:
        """An order named for a drone walks even when no neighbor is in range."""
        drones = {
            "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
            "d2": DroneState("d2", Vec3(500.0, 0.0, 10.0)),
        }
        order = Task("t1", Vec3(0.0, 30.0, 10.0))
        sim = SwarmSimulation(drones, {}, speed_mps=10.0)
        self.assertGreater(
            drones["d1"].position.distance_to(drones["d2"].position),
            sim.mesh.comm_range,
        )
        sim.mesh.pending_mission = {"d1": order}
        held = drones["d1"].position
        other = drones["d2"].position
        sim.step(dt=1.0)
        self.assertEqual(drones["d1"].active_task_id, "t1")
        self.assertEqual(order.assigned_to, "d1")
        self.assertAlmostEqual(drones["d1"].position.x, held.x)
        self.assertGreater(drones["d1"].position.y, held.y)
        self.assertEqual(
            (drones["d2"].position.x, drones["d2"].position.y, drones["d2"].position.z),
            (other.x, other.y, other.z),
        )

    def test_order_for_a_dead_drone_walks_from_a_living_position(self) -> None:
        """An order named for a dead drone is walked by a living drone from where it is."""
        drones = {
            "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0), alive=False),
            "d2": DroneState("d2", Vec3(40.0, 0.0, 10.0)),
        }
        order = Task("t-new", Vec3(40.0, 25.0, 10.0))
        sim = SwarmSimulation(drones, {}, speed_mps=10.0)
        sim.mesh.pending_mission = {"d1": order}
        held = drones["d2"].position
        dead = drones["d1"].position
        sim.step(dt=1.0)
        self.assertEqual(order.assigned_to, "d2")
        self.assertEqual(drones["d2"].active_task_id, "t-new")
        self.assertAlmostEqual(drones["d2"].position.x, held.x)
        self.assertGreater(drones["d2"].position.y, held.y)
        self.assertEqual(
            (drones["d1"].position.x, drones["d1"].position.y, drones["d1"].position.z),
            (dead.x, dead.y, dead.z),
        )

    def test_order_inside_nofly_holds_outside(self) -> None:
        """A target inside a no-fly zone must not be reached or entered."""
        cyl = NoFlyCylinder(center_x=50.0, center_y=0.0, radius=10.0, min_z=0.0, max_z=40.0)
        fence = GeofenceManager(zones=[cyl], safety_margin=0.0)
        drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
        tasks = {"t1": Task("t1", Vec3(50.0, 0.0, 10.0))}
        sim = SwarmSimulation(drones, tasks, speed_mps=10.0, geofence=fence)
        for _ in range(8):
            sim.step(dt=1.0)
            self.assertTrue(fence.is_safe(drones["d1"].position))
        self.assertFalse(tasks["t1"].completed)
        self.assertGreater(drones["d1"].position.x, 0.0)
        self.assertLess(drones["d1"].position.x, 40.0)

    def test_blocked_order_yields_to_a_reachable_one(self) -> None:
        """A drone held outside a no-fly zone takes a later reachable order."""
        cyl = NoFlyCylinder(center_x=50.0, center_y=0.0, radius=10.0, min_z=0.0, max_z=40.0)
        fence = GeofenceManager(zones=[cyl], safety_margin=0.0)
        drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
        blocked = Task("bad", Vec3(50.0, 0.0, 10.0), priority=1)
        sim = SwarmSimulation(drones, {"bad": blocked}, speed_mps=10.0, geofence=fence)
        for _ in range(6):
            sim.step(dt=1.0)
        self.assertTrue(fence.is_safe(drones["d1"].position))
        held = drones["d1"].position
        reachable = Task("good", Vec3(held.x, -40.0, 10.0), priority=5)
        sim.tasks["good"] = reachable
        sim.step(dt=1.0)
        self.assertEqual(drones["d1"].active_task_id, "good")
        self.assertEqual(reachable.assigned_to, "d1")
        self.assertIsNone(blocked.assigned_to)
        self.assertAlmostEqual(drones["d1"].position.x, held.x)
        self.assertLess(drones["d1"].position.y, held.y)
        self.assertTrue(fence.is_safe(drones["d1"].position))

    def test_order_past_the_bounds_yields_from_the_edge(self) -> None:
        """A drone stuck on the operational edge takes an order inside the box."""
        bounds = GeofenceBounds(Vec3(0.0, 0.0, 0.0), Vec3(100.0, 100.0, 50.0))
        fence = GeofenceManager(bounds=bounds, safety_margin=0.0)
        drones = {"d1": DroneState("d1", Vec3(10.0, 10.0, 10.0))}
        far = Task("far", Vec3(500.0, 10.0, 10.0), priority=1)
        sim = SwarmSimulation(drones, {"far": far}, speed_mps=10.0, geofence=fence)
        for _ in range(12):
            sim.step(dt=1.0)
        self.assertEqual(drones["d1"].position.x, 100.0)
        self.assertFalse(far.completed)
        held = drones["d1"].position
        near = Task("near", Vec3(10.0, 40.0, 10.0), priority=5)
        sim.tasks["near"] = near
        sim.step(dt=1.0)
        self.assertEqual(drones["d1"].active_task_id, "near")
        self.assertEqual(near.assigned_to, "d1")
        self.assertIsNone(far.assigned_to)
        self.assertLess(drones["d1"].position.x, held.x)
        self.assertGreater(drones["d1"].position.y, held.y)
        self.assertTrue(fence.is_safe(drones["d1"].position))

    def test_named_order_survives_an_idle_heartbeat(self) -> None:
        """An order named for an idle drone is not handed to a nearer stranger."""
        drones = {
            "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
            "d2": DroneState("d2", Vec3(500.0, 0.0, 10.0)),
        }
        sim = SwarmSimulation(drones, {}, speed_mps=10.0)
        for _ in range(5):
            sim.step(dt=1.0)
        order = Task("go", Vec3(490.0, 0.0, 10.0))
        sim.mesh.pending_mission = {"d1": order}
        held = drones["d1"].position
        other = drones["d2"].position
        sim.step(dt=1.0)
        self.assertEqual(order.assigned_to, "d1")
        self.assertEqual(drones["d1"].active_task_id, "go")
        self.assertGreater(drones["d1"].position.x, held.x)
        self.assertEqual(drones["d2"].position.x, other.x)

    def test_spent_drone_releases_the_order_where_the_other_stands(self) -> None:
        """A drone with no battery stops, and another walks the order from its own position."""
        drones = {
            "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0), battery=50.0),
            "d2": DroneState("d2", Vec3(0.0, 30.0, 10.0), battery=5.0),
        }
        order = Task("t1", Vec3(80.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"t1": order}, speed_mps=10.0)
        sim.step(dt=1.0)
        self.assertEqual(order.assigned_to, "d1")
        drones["d1"].battery = 0.0
        drones["d2"].battery = 100.0
        held = drones["d1"].position
        other = drones["d2"].position
        sim.step(dt=1.0)
        self.assertEqual(order.assigned_to, "d2")
        self.assertEqual(drones["d1"].position.x, held.x)
        self.assertEqual(drones["d2"].active_task_id, "t1")
        self.assertNotEqual(
            (drones["d2"].position.x, drones["d2"].position.y),
            (other.x, other.y),
        )
        self.assertNotEqual((drones["d2"].position.x, drones["d2"].position.y), (0.0, 0.0))

    def test_nonfinite_order_keeps_the_current_position(self) -> None:
        """A non-finite target must not replace a finite position."""
        drones = {
            "d1": DroneState("d1", Vec3(12.0, 4.0, 10.0)),
            "d2": DroneState("d2", Vec3(18.0, 4.0, 10.0)),
        }
        bad = Task("bad", Vec3(float("nan"), 4.0, 10.0), priority=9)
        good = Task("good", Vec3(12.0, 30.0, 10.0), priority=1)
        sim = SwarmSimulation(drones, {"bad": bad, "good": good}, speed_mps=10.0)
        held = drones["d1"].position
        sim.step(dt=1.0)
        pos = drones["d1"].position
        self.assertTrue(math.isfinite(pos.x) and math.isfinite(pos.y) and math.isfinite(pos.z))
        self.assertIsNone(bad.assigned_to)
        self.assertEqual(good.assigned_to, "d1")
        self.assertEqual(drones["d1"].active_task_id, "good")
        self.assertAlmostEqual(pos.x, held.x)
        self.assertGreater(pos.y, held.y)

    def test_nonfinite_order_under_different_key_releases_drone(self) -> None:
        """A drone must be unbound when a task stored under a distinct key turns non-finite."""
        drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
        tasks = {"k1": Task("order-1", Vec3(50.0, 0.0, 10.0))}
        sim = SwarmSimulation(drones, tasks, speed_mps=5.0)
        sim.step(dt=1.0)
        self.assertEqual(drones["d1"].active_task_id, "k1")
        self.assertAlmostEqual(drones["d1"].position.x, 5.0)
        tasks["k1"].target = Vec3(float("nan"), 0.0, 10.0)
        sim.step(dt=1.0)
        self.assertIsNone(drones["d1"].active_task_id)
        self.assertIsNone(tasks["k1"].assigned_to)
        tasks["k2"] = Task("order-2", Vec3(0.0, 30.0, 10.0))
        for _ in range(5):
            sim.step(dt=1.0)
        self.assertEqual(drones["d1"].active_task_id, "k2")
        self.assertEqual(tasks["k2"].assigned_to, "d1")
        self.assertGreater(drones["d1"].position.y, 0.0)

    def test_higher_priority_order_retargets_from_the_current_position(self) -> None:
        """A higher-priority order turns the drone from where it already is."""
        drones = {
            "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
            "d2": DroneState("d2", Vec3(15.0, 0.0, 10.0), battery=5.0),
        }
        low = Task("low", Vec3(100.0, 0.0, 10.0), priority=1)
        sim = SwarmSimulation(drones, {"low": low}, speed_mps=10.0)
        sim.step(dt=1.0)
        held = drones["d1"].position
        self.assertGreater(held.x, 0.0)
        high = Task("high", Vec3(held.x, 80.0, 10.0), priority=5)
        sim.tasks["high"] = high
        sim.step(dt=1.0)
        self.assertEqual(drones["d1"].active_task_id, "high")
        self.assertEqual(high.assigned_to, "d1")
        self.assertIsNone(low.assigned_to)
        self.assertAlmostEqual(drones["d1"].position.x, held.x)
        self.assertGreater(drones["d1"].position.y, held.y)

    def test_jammed_drone_order_is_walked_by_a_free_neighbor(self) -> None:
        """An order named for a jammed drone is walked by a free drone from where it stands."""
        drones = {
            "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
            "d2": DroneState("d2", Vec3(10.0, 0.0, 10.0)),
        }
        sim = SwarmSimulation(drones, {}, speed_mps=10.0)
        sim.mesh.jam("d1")
        order = Task("go", Vec3(10.0, 40.0, 10.0))
        sim.mesh.pending_mission = {"d1": order}
        held = drones["d1"].position
        other = drones["d2"].position
        sim.step(dt=1.0)
        self.assertEqual((drones["d1"].position.x, drones["d1"].position.y), (held.x, held.y))
        self.assertEqual(order.assigned_to, "d2")
        self.assertEqual(drones["d2"].active_task_id, "go")
        self.assertAlmostEqual(drones["d2"].position.x, other.x)
        self.assertGreater(drones["d2"].position.y, other.y)

    def test_unjam_leaves_the_order_with_the_drone_already_walking_it(self) -> None:
        """Clearing a jam must not pull the order back to the drone that was sitting still."""
        drones = {
            "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
            "d2": DroneState("d2", Vec3(80.0, 0.0, 10.0)),
        }
        sim = SwarmSimulation(drones, {}, speed_mps=10.0)
        sim.mesh.jam("d1")
        order = Task("go", Vec3(100.0, 0.0, 10.0))
        sim.mesh.pending_mission = {"d1": order}
        sim.step(dt=1.0)
        self.assertEqual(order.assigned_to, "d2")
        self.assertEqual(drones["d2"].position.x, 90.0)
        sim.mesh.clear_jam("d1")
        sim.step(dt=1.0)
        self.assertEqual(order.assigned_to, "d2")
        self.assertTrue(order.completed)
        self.assertEqual(drones["d2"].position.x, 100.0)
        self.assertEqual(drones["d1"].position.x, 0.0)
        self.assertIsNone(drones["d1"].active_task_id)

    def test_low_battery_drone_turns_for_a_higher_order(self) -> None:
        """A drone below the bid threshold still turns for a higher order while it can fly."""
        drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0), battery=20.0)}
        low = Task("low", Vec3(100.0, 0.0, 10.0), priority=1)
        sim = SwarmSimulation(drones, {"low": low}, speed_mps=10.0)
        sim.step(dt=1.0)
        drones["d1"].battery = 8.0
        held = drones["d1"].position
        high = Task("high", Vec3(held.x, 40.0, 10.0), priority=5)
        sim.tasks["high"] = high
        sim.step(dt=1.0)
        self.assertEqual(drones["d1"].active_task_id, "high")
        self.assertEqual(high.assigned_to, "d1")
        self.assertIsNone(low.assigned_to)
        self.assertAlmostEqual(drones["d1"].position.x, held.x)
        self.assertGreater(drones["d1"].position.y, held.y)

    def test_invalid_speed_keeps_position_and_clock(self) -> None:
        """Negative or non-finite speed must not walk the drone or advance time."""
        for speed in (-10.0, float("nan")):
            drones = {"d1": DroneState("d1", Vec3(10.0, 0.0, 10.0))}
            order = Task("t", Vec3(40.0, 0.0, 10.0))
            sim = SwarmSimulation(drones, {"t": order}, speed_mps=speed)
            with self.assertRaises(ValueError):
                sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 0.0)
            self.assertEqual(drones["d1"].position.x, 10.0)
            self.assertTrue(math.isfinite(drones["d1"].position.x))

    def test_nonfinite_position_does_not_keep_a_finite_order(self) -> None:
        """A drone with a non-finite position must not take an order a finite drone can walk."""
        drones = {
            "d1": DroneState("d1", Vec3(float("nan"), 4.0, 10.0)),
            "d2": DroneState("d2", Vec3(3.0, 4.0, 10.0)),
        }
        order = Task("go", Vec3(3.0, 30.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
        sim.step(dt=1.0)
        self.assertFalse(drones["d1"].position.is_finite())
        self.assertTrue(drones["d2"].position.is_finite())
        self.assertEqual(order.assigned_to, "d2")
        self.assertEqual(drones["d2"].active_task_id, "go")
        self.assertAlmostEqual(drones["d2"].position.x, 3.0)
        self.assertGreater(drones["d2"].position.y, 4.0)

    def test_invalid_heartbeat_timeout_does_not_move_anyone(self) -> None:
        """A negative or non-finite timeout must not steal an order or move a drone."""
        for timeout in (-1.0, float("nan")):
            drones = {
                "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
                "d2": DroneState("d2", Vec3(80.0, 0.0, 10.0)),
            }
            order = Task("go", Vec3(90.0, 0.0, 10.0))
            sim = SwarmSimulation(
                drones,
                {},
                coordinator=SwarmCoordinator(heartbeat_timeout=timeout),
                speed_mps=10.0,
            )
            sim.mesh.pending_mission = {"d1": order}
            with self.assertRaises(ValueError):
                sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 0.0)
            self.assertIsNone(order.assigned_to)
            self.assertEqual(drones["d1"].position.x, 0.0)
            self.assertEqual(drones["d2"].position.x, 80.0)

    def test_replaced_order_turns_from_the_current_position(self) -> None:
        """Replacing the active order keeps the drone and turns it from where it is."""
        drones = {
            "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
            "d2": DroneState("d2", Vec3(12.0, 0.0, 10.0), battery=5.0),
        }
        order = Task("go", Vec3(100.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
        sim.step(dt=1.0)
        held = drones["d1"].position
        self.assertGreater(held.x, 0.0)
        fresh = Task("go", Vec3(held.x, 40.0, 10.0))
        sim.tasks["go"] = fresh
        sim.step(dt=1.0)
        self.assertEqual(fresh.assigned_to, "d1")
        self.assertEqual(drones["d1"].active_task_id, "go")
        self.assertAlmostEqual(drones["d1"].position.x, held.x)
        self.assertGreater(drones["d1"].position.y, held.y)

    def test_drone_outside_the_box_walks_toward_an_inside_order(self) -> None:
        """A drone outside the operational box walks in toward an order inside it."""
        bounds = GeofenceBounds(Vec3(0.0, 0.0, 0.0), Vec3(100.0, 100.0, 50.0))
        fence = GeofenceManager(bounds=bounds, safety_margin=0.0)
        drones = {"d1": DroneState("d1", Vec3(-30.0, 10.0, 10.0))}
        order = Task("in", Vec3(40.0, 10.0, 10.0))
        sim = SwarmSimulation(drones, {"in": order}, speed_mps=10.0, geofence=fence)
        for _ in range(4):
            sim.step(dt=1.0)
        self.assertGreater(drones["d1"].position.x, 0.0)
        self.assertAlmostEqual(drones["d1"].position.y, 10.0)
        self.assertEqual(order.assigned_to, "d1")
        self.assertTrue(fence.is_safe(drones["d1"].position))

    def test_long_step_does_not_cross_a_nofly_slab(self) -> None:
        """One step must not leap a no-fly slab, and a near order is walked instead."""
        slab = NoFlyBox(Vec3(10.0, -1000.0, -1000.0), Vec3(14.0, 1000.0, 1000.0))
        fence = GeofenceManager(zones=[slab], safety_margin=0.0)
        drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
        far = Task("far", Vec3(80.0, 0.0, 10.0), priority=1)
        sim = SwarmSimulation(drones, {"far": far}, speed_mps=40.0, geofence=fence)
        start = drones["d1"].position
        sim.step(dt=1.0)
        held = drones["d1"].position
        self.assertFalse(slab.intersects_segment(start, held, 0.0))
        self.assertEqual(held.x, 0.0)
        near = Task("near", Vec3(-30.0, 0.0, 10.0), priority=5)
        sim.tasks["near"] = near
        sim.step(dt=1.0)
        self.assertEqual(near.assigned_to, "d1")
        self.assertTrue(near.completed)
        self.assertEqual(drones["d1"].position.x, -30.0)
        self.assertFalse(slab.intersects_segment(held, drones["d1"].position, 0.0))

    def test_missing_priority_does_not_stop_the_current_walk(self) -> None:
        """An order with no numeric priority must not abort the step."""
        drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
        low = Task("low", Vec3(40.0, 0.0, 10.0), priority=1)
        sim = SwarmSimulation(drones, {"low": low}, speed_mps=10.0)
        sim.step(dt=1.0)
        held = drones["d1"].position
        self.assertGreater(held.x, 0.0)
        sim.tasks["bad"] = Task("bad", Vec3(held.x, 30.0, 10.0), priority=None)
        sim.step(dt=1.0)
        self.assertEqual(drones["d1"].active_task_id, "low")
        self.assertEqual(low.assigned_to, "d1")
        self.assertIsNone(sim.tasks["bad"].assigned_to)
        self.assertGreater(drones["d1"].position.x, held.x)
        self.assertAlmostEqual(drones["d1"].position.y, held.y)

    def test_non_string_order_id_does_not_stop_the_walk(self) -> None:
        """An order id that is not a string must not stop the drone."""
        drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
        low = Task("low", Vec3(40.0, 0.0, 10.0), priority=1)
        sim = SwarmSimulation(drones, {"low": low}, speed_mps=10.0)
        sim.step(dt=1.0)
        held = drones["d1"].position
        self.assertGreater(held.x, 0.0)
        sim.tasks["x"] = Task(3, Vec3(held.x, 40.0, 10.0), priority=5)
        sim.step(dt=1.0)
        self.assertEqual(drones["d1"].active_task_id, "low")
        self.assertEqual(low.assigned_to, "d1")
        self.assertIsNone(sim.tasks["x"].assigned_to)
        self.assertGreater(drones["d1"].position.x, held.x)
        self.assertAlmostEqual(drones["d1"].position.y, held.y)

    def test_order_under_another_key_turns_from_the_current_position(self) -> None:
        """An order stored under a different key still turns the drone from where it is."""
        drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
        low = Task("low", Vec3(80.0, 0.0, 10.0), priority=1)
        sim = SwarmSimulation(drones, {"low": low}, speed_mps=10.0)
        sim.step(dt=1.0)
        held = drones["d1"].position
        self.assertGreater(held.x, 0.0)
        fresh = Task("low", Vec3(held.x, 40.0, 10.0), priority=5)
        sim.tasks["other"] = fresh
        sim.step(dt=1.0)
        self.assertEqual(fresh.assigned_to, "d1")
        self.assertEqual(drones["d1"].active_task_id, "other")
        self.assertIsNone(low.assigned_to)
        self.assertAlmostEqual(drones["d1"].position.x, held.x)
        self.assertGreater(drones["d1"].position.y, held.y)

    def test_missing_heartbeat_does_not_stop_the_walk(self) -> None:
        """A missing heartbeat must not abort a drone that is already walking."""
        drones = {
            "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
            "d2": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
        }
        order = Task("go", Vec3(80.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
        sim.step(dt=1.0)
        self.assertEqual(order.assigned_to, "d1")
        held = drones["d1"].position
        self.assertGreater(held.x, 0.0)
        drones["d1"].last_heartbeat = None
        sim.step(dt=1.0)
        self.assertEqual(order.assigned_to, "d1")
        self.assertEqual(drones["d1"].active_task_id, "go")
        self.assertGreater(drones["d1"].position.x, held.x)
        self.assertEqual(drones["d2"].position.x, 200.0)

    def test_missing_neighbor_set_does_not_stop_the_walk(self) -> None:
        """A missing neighbor set must not abort a drone that is walking."""
        drones = {
            "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
            "d2": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
        }
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
        sim.step(dt=1.0)
        self.assertEqual(order.assigned_to, "d1")
        held = drones["d1"].position
        self.assertGreater(held.x, 0.0)
        drones["d2"].neighbors = None
        sim.step(dt=1.0)
        self.assertEqual(order.assigned_to, "d1")
        self.assertGreater(drones["d1"].position.x, held.x)
        self.assertEqual(drones["d2"].position.x, 200.0)
        self.assertIsInstance(drones["d2"].neighbors, set)

    def test_missing_jam_set_does_not_stop_the_walk(self) -> None:
        """A missing jam set must not abort a drone that is walking."""
        drones = {
            "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
            "d2": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
        }
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
        sim.step(dt=1.0)
        self.assertEqual(order.assigned_to, "d1")
        held = drones["d1"].position
        self.assertGreater(held.x, 0.0)
        sim.mesh.jammed_nodes = None
        sim.step(dt=1.0)
        self.assertEqual(order.assigned_to, "d1")
        self.assertGreater(drones["d1"].position.x, held.x)
        self.assertEqual(drones["d2"].position.x, 200.0)
        self.assertIsInstance(sim.mesh.jammed_nodes, set)

    def test_bad_pending_mission_does_not_stop_the_walk(self) -> None:
        """A pending mission that is not a map must not abort the walk."""
        drones = {
            "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
            "d2": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
        }
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
        sim.step(dt=1.0)
        self.assertEqual(order.assigned_to, "d1")
        held = drones["d1"].position
        self.assertGreater(held.x, 0.0)
        sim.mesh.pending_mission = "go"
        sim.step(dt=1.0)
        self.assertEqual(order.assigned_to, "d1")
        self.assertGreater(drones["d1"].position.x, held.x)
        self.assertEqual(drones["d2"].position.x, 200.0)

    def test_missing_task_map_does_not_advance_or_move(self) -> None:
        """A missing task map must not advance time or move the drone."""
        drones = {
            "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
            "d2": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
        }
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
        sim.step(dt=1.0)
        self.assertEqual(order.assigned_to, "d1")
        held = drones["d1"].position
        clock = sim.sim_time
        sim.tasks = None
        with self.assertRaises(ValueError):
            sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, clock)
        self.assertEqual(drones["d1"].position.x, held.x)
        self.assertEqual(drones["d2"].position.x, 200.0)

    def test_missing_drone_map_does_not_advance_or_move(self) -> None:
        """A missing drone map must not advance time or move the drone."""
        drones = {
            "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
            "d2": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
        }
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
        sim.step(dt=1.0)
        self.assertEqual(order.assigned_to, "d1")
        held = drones["d1"].position
        clock = sim.sim_time
        sim.drones = None
        with self.assertRaises(ValueError):
            sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, clock)
        self.assertEqual(drones["d1"].position.x, held.x)
        self.assertEqual(drones["d2"].position.x, 200.0)

    def test_missing_mesh_does_not_advance_or_move(self) -> None:
        """A missing mesh must not advance time or move the drone."""
        drones = {
            "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
            "d2": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
        }
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
        sim.step(dt=1.0)
        self.assertEqual(order.assigned_to, "d1")
        held = drones["d1"].position
        clock = sim.sim_time
        sim.mesh = None
        with self.assertRaises(ValueError):
            sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, clock)
        self.assertEqual(drones["d1"].position.x, held.x)
        self.assertEqual(drones["d2"].position.x, 200.0)

    def test_blank_task_entry_does_not_stop_the_current_walk(self) -> None:
        """A blank task entry must not abort the order already being walked."""
        drones = {
            "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
            "d2": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
        }
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
        sim.step(dt=1.0)
        self.assertEqual(drones["d1"].position.x, 10.0)
        sim.tasks["junk"] = None
        sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 2.0)
        self.assertEqual(drones["d1"].position.x, 20.0)
        self.assertEqual(order.assigned_to, "d1")
        self.assertEqual(drones["d2"].position.x, 200.0)

    def test_blank_drone_entry_does_not_stop_the_current_walk(self) -> None:
        """A blank drone entry must not abort the order already being walked."""
        drones = {
            "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
            "d2": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
        }
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
        sim.step(dt=1.0)
        self.assertEqual(drones["d1"].position.x, 10.0)
        sim.drones["ghost"] = None
        sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 2.0)
        self.assertEqual(drones["d1"].position.x, 20.0)
        self.assertEqual(order.assigned_to, "d1")
        self.assertEqual(drones["d2"].position.x, 200.0)

    def test_bad_geofence_does_not_stop_the_current_walk(self) -> None:
        """A geofence that is not a manager must not abort the walk."""
        drones = {
            "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
            "d2": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
        }
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
        sim.step(dt=1.0)
        self.assertEqual(drones["d1"].position.x, 10.0)
        sim.geofence = "nope"
        sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 2.0)
        self.assertEqual(drones["d1"].position.x, 20.0)
        self.assertEqual(order.assigned_to, "d1")
        self.assertEqual(drones["d2"].position.x, 200.0)

    def test_blank_active_order_turns_to_the_waiting_one(self) -> None:
        """A blank active entry must free the drone for the waiting order."""
        drones = {
            "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
            "d2": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
        }
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
        sim.step(dt=1.0)
        self.assertEqual(drones["d1"].position.x, 10.0)
        waiting = Task("near", Vec3(-30.0, 0.0, 10.0), priority=5)
        sim.tasks["go"] = "nope"
        sim.tasks["near"] = waiting
        sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 2.0)
        self.assertEqual(waiting.assigned_to, "d1")
        self.assertEqual(drones["d1"].position.x, 0.0)
        self.assertEqual(drones["d2"].position.x, 200.0)

    def test_bad_battery_releases_the_order_where_the_other_stands(self) -> None:
        """A battery reading that is not a number must free the order."""
        drones = {
            "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
            "d2": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
        }
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
        sim.step(dt=1.0)
        self.assertEqual(drones["d1"].position.x, 10.0)
        drones["d1"].battery = "full"
        sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 2.0)
        self.assertEqual(drones["d1"].position.x, 10.0)
        self.assertEqual(order.assigned_to, "d2")
        self.assertEqual(drones["d2"].position.x, 190.0)

    def test_missing_position_releases_the_order_where_the_other_stands(self) -> None:
        """A missing position must free the order for a drone that still has one."""
        drones = {
            "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
            "d2": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
        }
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
        sim.step(dt=1.0)
        self.assertEqual(drones["d1"].position.x, 10.0)
        drones["d1"].position = None
        sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 2.0)
        self.assertIsNone(drones["d1"].position)
        self.assertEqual(order.assigned_to, "d2")
        self.assertEqual(drones["d2"].position.x, 190.0)

    def test_missing_target_turns_to_the_waiting_order(self) -> None:
        """A missing target must free the drone for the waiting order."""
        drones = {
            "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
            "d2": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
        }
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
        sim.step(dt=1.0)
        self.assertEqual(drones["d1"].position.x, 10.0)
        order.target = None
        waiting = Task("near", Vec3(-30.0, 0.0, 10.0), priority=5)
        sim.tasks["near"] = waiting
        sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 2.0)
        self.assertEqual(waiting.assigned_to, "d1")
        self.assertEqual(drones["d1"].position.x, 0.0)
        self.assertEqual(drones["d2"].position.x, 200.0)

    def test_non_boolean_alive_releases_the_order_where_the_other_stands(self) -> None:
        """An alive flag that is not True must free the order."""
        drones = {
            "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
            "d2": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
        }
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
        sim.step(dt=1.0)
        self.assertEqual(drones["d1"].position.x, 10.0)
        drones["d1"].alive = "no"
        sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 2.0)
        self.assertEqual(drones["d1"].position.x, 10.0)
        self.assertEqual(order.assigned_to, "d2")
        self.assertEqual(drones["d2"].position.x, 190.0)

    def test_unnamed_holder_releases_the_order_where_the_other_stands(self) -> None:
        """A holder with no real name must free the order."""
        for name in (None, "", 3):
            drones = {
                "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
                "d2": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
            }
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
            sim.step(dt=1.0)
            self.assertEqual(drones["d1"].position.x, 10.0)
            drones["d1"].drone_id = name
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 2.0)
            self.assertEqual(drones["d1"].position.x, 10.0)
            self.assertEqual(order.assigned_to, "d2")
            self.assertEqual(drones["d2"].position.x, 190.0)

    def test_cleared_active_order_walks_from_the_current_position(self) -> None:
        """An order the holder is not walking must be walked from here."""
        for active in (None, "other", 3):
            drones = {
                "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
                "d2": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
            }
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
            sim.step(dt=1.0)
            self.assertEqual(drones["d1"].position.x, 10.0)
            drones["d1"].active_task_id = active
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 2.0)
            self.assertEqual(order.assigned_to, "d1")
            self.assertEqual(drones["d1"].position.x, 20.0)
            self.assertEqual(drones["d2"].position.x, 200.0)

    def test_finished_order_turns_to_the_waiting_one(self) -> None:
        """A finished order must free the closer drone for the next one."""
        drones = {
            "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
            "d2": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
        }
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
        sim.step(dt=1.0)
        self.assertEqual(drones["d1"].position.x, 10.0)
        order.completed = True
        waiting = Task("near", Vec3(-30.0, 0.0, 10.0), priority=5)
        sim.tasks["near"] = waiting
        sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 2.0)
        self.assertEqual(waiting.assigned_to, "d1")
        self.assertEqual(drones["d1"].position.x, 0.0)
        self.assertEqual(drones["d2"].position.x, 200.0)

    def test_jam_on_the_walker_releases_the_order_where_the_other_stands(self) -> None:
        """A jam on the walker must stop it and hand the order to the other drone."""
        drones = {
            "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
            "d2": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
        }
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
        sim.step(dt=1.0)
        self.assertEqual(drones["d1"].position.x, 10.0)
        self.assertEqual(order.assigned_to, "d1")
        sim.mesh.jam("d1")
        sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 2.0)
        self.assertEqual(drones["d1"].position.x, 10.0)
        self.assertEqual(order.assigned_to, "d2")
        self.assertEqual(drones["d2"].position.x, 190.0)

    def test_bad_comm_range_does_not_stop_the_current_walk(self) -> None:
        """A comm range that is not a number must not abort the walk."""
        for span in ("far", None):
            drones = {
                "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
                "d2": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
            }
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
            sim.step(dt=1.0)
            self.assertEqual(drones["d1"].position.x, 10.0)
            sim.mesh.comm_range = span
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 2.0)
            self.assertEqual(drones["d1"].position.x, 20.0)
            self.assertEqual(order.assigned_to, "d1")
            self.assertEqual(drones["d2"].position.x, 200.0)

    def test_bad_packet_loss_does_not_stop_the_current_walk(self) -> None:
        """A packet loss that is not a number must not abort the walk."""
        for loss in ("no", None):
            drones = {
                "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
                "d2": DroneState("d2", Vec3(100.0, 0.0, 10.0)),
            }
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
            sim.step(dt=1.0)
            self.assertEqual(drones["d1"].position.x, 10.0)
            self.assertIn("d2", drones["d1"].neighbors)
            sim.mesh.packet_loss = loss
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 2.0)
            self.assertEqual(drones["d1"].position.x, 20.0)
            self.assertEqual(order.assigned_to, "d1")
            self.assertIn("d2", drones["d1"].neighbors)

    def test_missing_link_roll_does_not_stop_the_current_walk(self) -> None:
        """A missing link roll must not abort the walk or drop the neighbor."""
        drones = {
            "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
            "d2": DroneState("d2", Vec3(100.0, 0.0, 10.0)),
        }
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
        sim.step(dt=1.0)
        self.assertEqual(drones["d1"].position.x, 10.0)
        self.assertIn("d2", drones["d1"].neighbors)
        sim.mesh._rng = None
        sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 2.0)
        self.assertEqual(drones["d1"].position.x, 20.0)
        self.assertEqual(order.assigned_to, "d1")
        self.assertIn("d2", drones["d1"].neighbors)

    def test_bad_zone_list_does_not_stop_the_walk(self) -> None:
        """A zone list that is not zones must not keep the drone from walking."""
        for zones in (None, ["nope"]):
            drones = {
                "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
                "d2": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
            }
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            fence = GeofenceManager()
            fence.zones = zones
            sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0, geofence=fence)
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 1.0)
            self.assertEqual(drones["d1"].position.x, 10.0)
            self.assertEqual(order.assigned_to, "d1")
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 2.0)
            self.assertEqual(drones["d1"].position.x, 20.0)
            self.assertEqual(drones["d2"].position.x, 200.0)

    def test_unmeasurable_cylinder_does_not_stop_the_walk(self) -> None:
        """A cylinder that cannot be measured must not keep the drone from walking."""
        zones = (
            NoFlyCylinder(80.0, 80.0, "wide"),
            NoFlyCylinder(80.0, 80.0, None),
            NoFlyCylinder(None, 80.0, 5.0),
        )
        for zone in zones:
            drones = {
                "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
                "d2": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
            }
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            fence = GeofenceManager(zones=[zone], safety_margin=0.0)
            sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0, geofence=fence)
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 1.0)
            self.assertEqual(drones["d1"].position.x, 10.0)
            self.assertEqual(order.assigned_to, "d1")
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 2.0)
            self.assertEqual(drones["d1"].position.x, 20.0)
            self.assertEqual(drones["d2"].position.x, 200.0)

    def test_bad_safety_margin_does_not_stop_the_walk(self) -> None:
        """A safety margin that is not a number must not keep the drone from walking."""
        zone = NoFlyCylinder(80.0, 80.0, 5.0)
        for margin in ("wide", None):
            drones = {
                "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
                "d2": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
            }
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            fence = GeofenceManager(zones=[zone], safety_margin=0.0)
            fence.safety_margin = margin
            sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0, geofence=fence)
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 1.0)
            self.assertEqual(drones["d1"].position.x, 10.0)
            self.assertEqual(order.assigned_to, "d1")
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 2.0)
            self.assertEqual(drones["d1"].position.x, 20.0)
            self.assertEqual(drones["d2"].position.x, 200.0)

    def test_unmeasurable_box_does_not_stop_the_walk(self) -> None:
        """A box that cannot be measured must not keep the drone from walking."""
        boxes = (
            NoFlyBox(Vec3("a", 0.0, 0.0), Vec3(1.0, 1.0, 1.0)),
            NoFlyBox(None, Vec3(1.0, 1.0, 1.0)),
        )
        for box in boxes:
            drones = {
                "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
                "d2": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
            }
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            fence = GeofenceManager(zones=[box], safety_margin=0.0)
            sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0, geofence=fence)
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 1.0)
            self.assertEqual(drones["d1"].position.x, 10.0)
            self.assertEqual(order.assigned_to, "d1")
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 2.0)
            self.assertEqual(drones["d1"].position.x, 20.0)
            self.assertEqual(drones["d2"].position.x, 200.0)

    def test_unmeasurable_bounds_do_not_stop_the_walk(self) -> None:
        """Bounds that cannot be measured must not keep the drone from walking."""
        cases = (
            GeofenceBounds(Vec3("a", -100.0, 0.0), Vec3(100.0, 100.0, 50.0)),
            GeofenceBounds(None, Vec3(100.0, 100.0, 50.0)),
            "box",
        )
        for bounds in cases:
            drones = {
                "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
                "d2": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
            }
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            fence = GeofenceManager()
            fence.bounds = bounds
            sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0, geofence=fence)
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 1.0)
            self.assertEqual(drones["d1"].position.x, 10.0)
            self.assertEqual(order.assigned_to, "d1")
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 2.0)
            self.assertEqual(drones["d1"].position.x, 20.0)
            self.assertEqual(drones["d2"].position.x, 200.0)

    def test_unmeasurable_target_turns_to_the_waiting_order(self) -> None:
        """A target component that is not a number must free the closer drone."""
        for bad in ("east", None):
            drones = {
                "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
                "d2": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
            }
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
            sim.step(dt=1.0)
            self.assertEqual(drones["d1"].position.x, 10.0)
            order.target = Vec3(bad, 0.0, 10.0)
            waiting = Task("near", Vec3(-30.0, 0.0, 10.0), priority=5)
            sim.tasks["near"] = waiting
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 2.0)
            self.assertEqual(waiting.assigned_to, "d1")
            self.assertEqual(drones["d1"].position.x, 0.0)
            self.assertEqual(drones["d2"].position.x, 200.0)

    def test_blank_pending_entry_does_not_stop_the_current_walk(self) -> None:
        """A pending entry that is not an order must not abort the walk."""
        for junk in ("nope", None):
            drones = {
                "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
                "d2": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
            }
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
            sim.step(dt=1.0)
            self.assertEqual(drones["d1"].position.x, 10.0)
            sim.mesh.pending_mission = {"d1": junk}
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 2.0)
            self.assertEqual(drones["d1"].position.x, 20.0)
            self.assertEqual(order.assigned_to, "d1")
            self.assertEqual(drones["d2"].position.x, 200.0)

    def test_bad_holder_battery_does_not_stop_the_other_walk(self) -> None:
        """A holder battery that is not a number must not abort the other drone."""
        for reading in ("full", None):
            drones = {
                "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
                "d2": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
            }
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
            sim.step(dt=1.0)
            self.assertEqual(drones["d1"].position.x, 10.0)
            drones["d1"].battery = reading
            side = Task("side", Vec3(160.0, 0.0, 10.0))
            side.assigned_to = "d1"
            sim.mesh.pending_mission = {"d2": side}
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 2.0)
            self.assertEqual(drones["d1"].position.x, 10.0)
            self.assertEqual(side.assigned_to, "d2")
            self.assertEqual(drones["d2"].position.x, 190.0)

    def test_unhashable_assignee_does_not_stop_the_current_walk(self) -> None:
        """An assignee that is not a name must not abort the walk."""
        for bad in (["d1"], {"id": "d1"}):
            drones = {
                "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
                "d2": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
            }
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
            sim.step(dt=1.0)
            self.assertEqual(drones["d1"].position.x, 10.0)
            order.assigned_to = bad
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 2.0)
            self.assertEqual(drones["d1"].position.x, 20.0)
            self.assertEqual(order.assigned_to, "d1")
            self.assertEqual(drones["d2"].position.x, 200.0)

    def test_unhashable_active_pointer_walks_from_the_current_position(self) -> None:
        """An active pointer that is not a name must not abort the walk."""
        for active in (["go"], {"id": "go"}):
            drones = {
                "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
                "d2": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
            }
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
            sim.step(dt=1.0)
            self.assertEqual(drones["d1"].position.x, 10.0)
            drones["d1"].active_task_id = active
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 2.0)
            self.assertEqual(order.assigned_to, "d1")
            self.assertEqual(drones["d1"].position.x, 20.0)
            self.assertEqual(drones["d2"].position.x, 200.0)

    def test_unhashable_previous_order_turns_to_the_pending_one(self) -> None:
        """A previous pointer that is not a name must not block the new order."""
        for active in (["go"], {"id": "go"}):
            drones = {
                "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
                "d2": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
            }
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
            sim.step(dt=1.0)
            self.assertEqual(drones["d1"].position.x, 10.0)
            drones["d1"].active_task_id = active
            side = Task("side", Vec3(-30.0, 0.0, 10.0), priority=5)
            sim.mesh.pending_mission = {"d1": side}
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 2.0)
            self.assertEqual(side.assigned_to, "d1")
            self.assertEqual(drones["d1"].position.x, 0.0)
            self.assertEqual(order.assigned_to, "d2")
            self.assertEqual(drones["d2"].position.x, 190.0)

    def test_non_boolean_completed_does_not_stop_the_walk(self) -> None:
        """A completed flag that is not True must not stop the walk."""
        for flag in ("no", "yes", 1):
            drones = {
                "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
                "d2": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
            }
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
            sim.step(dt=1.0)
            self.assertEqual(drones["d1"].position.x, 10.0)
            order.completed = flag
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 2.0)
            self.assertEqual(drones["d1"].position.x, 20.0)
            self.assertEqual(order.assigned_to, "d1")
            self.assertEqual(drones["d2"].position.x, 200.0)

    def test_jam_list_stops_the_walker_and_frees_the_order(self) -> None:
        """A list or tuple of jammed names must stop that drone."""
        for jammed in (["d1"], ("d1",)):
            drones = {
                "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
                "d2": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
            }
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
            sim.step(dt=1.0)
            self.assertEqual(drones["d1"].position.x, 10.0)
            sim.mesh.jammed_nodes = jammed
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 2.0)
            self.assertEqual(drones["d1"].position.x, 10.0)
            self.assertEqual(order.assigned_to, "d2")
            self.assertEqual(drones["d2"].position.x, 190.0)

    def test_jam_name_stops_the_walker_and_frees_the_order(self) -> None:
        """A single jammed name must stop that drone."""
        drones = {
            "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
            "d2": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
        }
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
        sim.step(dt=1.0)
        self.assertEqual(drones["d1"].position.x, 10.0)
        sim.mesh.jammed_nodes = "d1"
        sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 2.0)
        self.assertEqual(sim.mesh.jammed_nodes, {"d1"})
        self.assertEqual(drones["d1"].position.x, 10.0)
        self.assertEqual(order.assigned_to, "d2")
        self.assertEqual(drones["d2"].position.x, 190.0)

    def test_drone_filed_under_another_key_keeps_walking(self) -> None:
        """A drone stored under another key must keep the order it is walking."""
        drones = {
            "alpha": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
            "beta": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
        }
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
        sim.step(dt=1.0)
        self.assertEqual(drones["alpha"].position.x, 10.0)
        self.assertEqual(order.assigned_to, "d1")
        sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 2.0)
        self.assertEqual(drones["alpha"].position.x, 20.0)
        self.assertEqual(order.assigned_to, "d1")
        self.assertEqual(drones["beta"].position.x, 200.0)

    def test_order_under_an_integer_key_turns_from_the_current_position(self) -> None:
        """A higher order filed under an integer key must be walked from here."""
        drones = {
            "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
            "d2": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
        }
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
        sim.step(dt=1.0)
        self.assertEqual(drones["d1"].position.x, 10.0)
        high = Task("near", Vec3(-30.0, 0.0, 10.0), priority=5)
        sim.tasks[1] = high
        sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 2.0)
        self.assertEqual(high.assigned_to, "d1")
        self.assertEqual(drones["d1"].position.x, 0.0)
        self.assertEqual(order.assigned_to, "d2")
        self.assertEqual(drones["d2"].position.x, 190.0)
        sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 3.0)
        self.assertEqual(drones["d1"].active_task_id, 1)
        self.assertEqual(drones["d1"].position.x, -10.0)
        self.assertEqual(drones["d2"].position.x, 180.0)

    def test_swapped_bounds_hold_the_drone_on_the_edge(self) -> None:
        """Swapped operational corners must still hold the drone on the edge."""
        bounds = GeofenceBounds(Vec3(50.0, 100.0, 50.0), Vec3(0.0, 0.0, 0.0))
        fence = GeofenceManager(bounds=bounds, safety_margin=0.0)
        drones = {"d1": DroneState("d1", Vec3(10.0, 10.0, 10.0))}
        order = Task("far", Vec3(500.0, 10.0, 10.0))
        sim = SwarmSimulation(drones, {"far": order}, speed_mps=10.0, geofence=fence)
        for _ in range(6):
            sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 6.0)
        self.assertEqual(drones["d1"].position.x, 50.0)
        self.assertEqual(drones["d1"].position.y, 10.0)
        self.assertFalse(order.completed)

    def test_swapped_nofly_box_is_not_flown_through(self) -> None:
        """A no-fly box with swapped corners must still be avoided."""
        box = NoFlyBox(Vec3(20.0, 5.0, 0.0), Vec3(10.0, -5.0, 40.0))
        fence = GeofenceManager(zones=[box], safety_margin=0.0)
        drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0, geofence=fence)
        for _ in range(4):
            sim.step(dt=1.0)
            self.assertTrue(fence.is_safe(drones["d1"].position))
        self.assertFalse(order.completed)
        self.assertGreater(drones["d1"].position.y, 0.0)
        self.assertLess(drones["d1"].position.x, 40.0)

    def test_swapped_cylinder_span_is_not_flown_through(self) -> None:
        """A cylinder with swapped heights must still be avoided."""
        cyl = NoFlyCylinder(10.0, 0.0, 5.0, min_z=40.0, max_z=0.0)
        fence = GeofenceManager(zones=[cyl], safety_margin=0.0)
        drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0, geofence=fence)
        for _ in range(4):
            sim.step(dt=1.0)
            self.assertTrue(fence.is_safe(drones["d1"].position))
        self.assertFalse(order.completed)
        self.assertGreater(drones["d1"].position.y, 0.0)
        self.assertLess(drones["d1"].position.x, 40.0)

    def test_drone_inside_a_cylinder_steps_out_toward_the_order(self) -> None:
        """A drone inside a no-fly cylinder must step out toward its order."""
        cyl = NoFlyCylinder(0.0, 0.0, 8.0, min_z=0.0, max_z=40.0)
        fence = GeofenceManager(zones=[cyl], safety_margin=0.0)
        drones = {
            "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
            "d2": DroneState("d2", Vec3(100.0, 0.0, 10.0)),
        }
        order = Task("out", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"out": order}, speed_mps=10.0, geofence=fence)
        self.assertFalse(fence.is_safe(drones["d1"].position))
        sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 1.0)
        self.assertTrue(fence.is_safe(drones["d1"].position))
        self.assertEqual(order.assigned_to, "d1")
        self.assertNotEqual(drones["d1"].position, Vec3(0.0, 0.0, 10.0))
        self.assertEqual(drones["d2"].position.x, 100.0)
        self.assertFalse(order.completed)

    def test_drone_deep_inside_a_cylinder_crawls_toward_the_order(self) -> None:
        """A drone that cannot exit in one step must still move toward the order."""
        cyl = NoFlyCylinder(0.0, 0.0, 30.0, min_z=0.0, max_z=40.0)
        fence = GeofenceManager(zones=[cyl], safety_margin=0.0)
        drones = {
            "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
            "d2": DroneState("d2", Vec3(300.0, 0.0, 10.0)),
        }
        order = Task("out", Vec3(80.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"out": order}, speed_mps=10.0, geofence=fence)
        sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 1.0)
        self.assertEqual(drones["d1"].position.x, 10.0)
        self.assertEqual(drones["d1"].position.y, 0.0)
        self.assertEqual(order.assigned_to, "d1")
        self.assertFalse(fence.is_safe(drones["d1"].position))
        self.assertEqual(drones["d2"].position.x, 300.0)
        self.assertFalse(order.completed)

    def test_arrival_inside_a_cylinder_does_not_complete(self) -> None:
        """Reaching a target inside a no-fly zone must not finish the order."""
        cyl = NoFlyCylinder(0.0, 0.0, 30.0, min_z=0.0, max_z=40.0)
        fence = GeofenceManager(zones=[cyl], safety_margin=0.0)
        drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
        order = Task("in", Vec3(10.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"in": order}, speed_mps=10.0, geofence=fence)
        sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 1.0)
        self.assertEqual(drones["d1"].position.x, 10.0)
        self.assertFalse(fence.is_safe(drones["d1"].position))
        self.assertFalse(order.completed)
        self.assertEqual(order.assigned_to, "d1")

    def test_drone_inside_skirts_a_second_cylinder(self) -> None:
        """A drone inside one zone must go around a second zone on the way out."""
        inner = NoFlyCylinder(0.0, 0.0, 40.0, min_z=0.0, max_z=40.0)
        block = NoFlyCylinder(25.0, 0.0, 8.0, min_z=0.0, max_z=40.0)
        fence = GeofenceManager(zones=[inner, block], safety_margin=0.0)
        drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
        order = Task("out", Vec3(80.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"out": order}, speed_mps=10.0, geofence=fence)
        for _ in range(8):
            sim.step(dt=1.0)
            self.assertFalse(block.contains(drones["d1"].position, 0.0))
        self.assertEqual(sim.sim_time, 8.0)
        self.assertFalse(order.completed)
        self.assertEqual(order.assigned_to, "d1")
        self.assertNotEqual(
            (drones["d1"].position.x, drones["d1"].position.y),
            (10.0, 0.0),
        )

    def test_duplicate_name_does_not_start_a_second_walk(self) -> None:
        """A second drone with the same name must not walk an order already underway."""
        drones = {
            "far": DroneState("d1", Vec3(200.0, 0.0, 10.0)),
            "near": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
        }
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
        sim.step(dt=1.0)
        self.assertEqual(drones["near"].position.x, 10.0)
        self.assertEqual(drones["far"].position.x, 200.0)
        self.assertEqual(order.assigned_to, "d1")
        sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 2.0)
        self.assertEqual(drones["near"].position.x, 20.0)
        self.assertEqual(drones["far"].position.x, 200.0)
        self.assertEqual(drones["near"].active_task_id, "go")
        self.assertIsNone(drones["far"].active_task_id)

    def test_two_active_copies_only_the_closer_walks(self) -> None:
        """Only the closer drone may walk when two share an active order."""
        drones = {
            "far": DroneState("d1", Vec3(200.0, 0.0, 10.0)),
            "near": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
        }
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
        sim.step(dt=1.0)
        self.assertEqual(drones["near"].position.x, 10.0)
        drones["far"].active_task_id = "go"
        sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 2.0)
        self.assertEqual(drones["near"].position.x, 20.0)
        self.assertEqual(drones["far"].position.x, 200.0)
        self.assertEqual(drones["near"].active_task_id, "go")
        self.assertIsNone(drones["far"].active_task_id)

    def test_dead_closer_copy_does_not_block_the_live_walk(self) -> None:
        """A dead closer copy must not keep the live drone from walking."""
        drones = {
            "far": DroneState("d1", Vec3(200.0, 0.0, 10.0)),
            "near": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
        }
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
        sim.step(dt=1.0)
        self.assertEqual(drones["near"].position.x, 10.0)
        drones["near"].alive = False
        drones["near"].active_task_id = "go"
        drones["far"].active_task_id = "go"
        sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 2.0)
        self.assertEqual(drones["near"].position.x, 10.0)
        self.assertEqual(drones["far"].position.x, 190.0)
        self.assertIsNone(drones["near"].active_task_id)
        self.assertEqual(drones["far"].active_task_id, "go")

    def test_dead_holder_gives_the_order_to_the_live_namesake(self) -> None:
        """A dead holder must hand the order to the live drone of the same name."""
        drones = {
            "far": DroneState("d1", Vec3(200.0, 0.0, 10.0)),
            "near": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
        }
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
        sim.step(dt=1.0)
        self.assertEqual(drones["near"].position.x, 10.0)
        self.assertEqual(drones["near"].active_task_id, "go")
        drones["near"].alive = False
        sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 2.0)
        self.assertEqual(drones["near"].position.x, 10.0)
        self.assertIsNone(drones["near"].active_task_id)
        self.assertEqual(drones["far"].position.x, 190.0)
        self.assertEqual(drones["far"].active_task_id, "go")
        self.assertEqual(order.assigned_to, "d1")

    def test_unhashable_drone_name_does_not_stop_the_current_walk(self) -> None:
        """A neighbor with an unusable name must not stop the drone that is walking."""
        for name in (["d2"], {"id": "d2"}):
            drones = {
                "near": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
                "far": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
            }
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
            sim.step(dt=1.0)
            self.assertEqual(drones["near"].position.x, 10.0)
            drones["far"].drone_id = name
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 2.0)
            self.assertEqual(drones["near"].position.x, 20.0)
            self.assertEqual(drones["far"].position.x, 200.0)
            self.assertEqual(order.assigned_to, "d1")

    def test_lost_name_releases_the_order_where_the_other_stands(self) -> None:
        """A drone filed under another key must free the order when its name stops being real."""
        for name in ("", 3, ["d1"]):
            drones = {
                "alpha": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
                "d2": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
            }
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
            sim.step(dt=1.0)
            self.assertEqual(drones["alpha"].position.x, 10.0)
            self.assertEqual(order.assigned_to, "d1")
            drones["alpha"].drone_id = name
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 2.0)
            self.assertEqual(drones["alpha"].position.x, 10.0)
            self.assertIsNone(drones["alpha"].active_task_id)
            self.assertEqual(drones["d2"].position.x, 190.0)
            self.assertEqual(order.assigned_to, "d2")

    def test_pending_holder_with_a_bad_name_does_not_stop_the_walk(self) -> None:
        """A pending order whose holder has no usable name must not stop the current walk."""
        for name in (["ghost"], {"id": "ghost"}):
            drones = {
                "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
                "d2": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
                "ghost": DroneState("ghost", Vec3(300.0, 0.0, 10.0)),
            }
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            mesh = MeshNetwork()
            sim = SwarmSimulation(drones, {"go": order}, mesh=mesh, speed_mps=10.0)
            sim.step(dt=1.0)
            self.assertEqual(drones["d1"].position.x, 10.0)
            self.assertEqual(order.assigned_to, "d1")
            drones["ghost"].drone_id = name
            mesh.pending_mission = {
                "d2": Task("side", Vec3(160.0, 0.0, 10.0), assigned_to="ghost"),
            }
            sim.step(dt=1.0)
            side = sim.tasks["side"]
            self.assertEqual(sim.sim_time, 2.0)
            self.assertEqual(drones["d1"].position.x, 20.0)
            self.assertEqual(drones["d1"].active_task_id, "go")
            self.assertEqual(order.assigned_to, "d1")
            self.assertEqual(drones["d2"].position.x, 190.0)
            self.assertEqual(drones["d2"].active_task_id, "side")
            self.assertEqual(side.assigned_to, "d2")
            self.assertEqual(drones["ghost"].position.x, 300.0)

    def test_zone_map_is_not_flown_through(self) -> None:
        """A real cylinder kept as a map or by itself must not be flown through."""
        cylinder = NoFlyCylinder(15.0, 0.0, radius=5.0, min_z=0.0, max_z=40.0)
        for zones in ({"hole": cylinder}, cylinder):
            drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            fence = GeofenceManager(safety_margin=0.0)
            fence.zones = zones
            sim = SwarmSimulation(drones, {"go": order}, geofence=fence, speed_mps=10.0)
            for _ in range(4):
                sim.step(dt=1.0)
                self.assertFalse(cylinder.contains(drones["d1"].position, 0.0))
            self.assertFalse(order.completed)
            self.assertGreater(drones["d1"].position.y, 0.0)
            self.assertLess(drones["d1"].position.x, 40.0)
            self.assertEqual(order.assigned_to, "d1")

    def test_zone_handed_to_the_fence_is_not_flown_through(self) -> None:
        """A cylinder handed to the fence as a map or by itself must not be flown through."""
        cylinder = NoFlyCylinder(15.0, 0.0, radius=5.0, min_z=0.0, max_z=40.0)
        for zones in ({"hole": cylinder}, cylinder):
            drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            fence = GeofenceManager(zones=zones, safety_margin=0.0)
            sim = SwarmSimulation(drones, {"go": order}, geofence=fence, speed_mps=10.0)
            for _ in range(4):
                sim.step(dt=1.0)
                self.assertFalse(cylinder.contains(drones["d1"].position, 0.0))
            self.assertFalse(order.completed)
            self.assertGreater(drones["d1"].position.y, 0.0)
            self.assertLess(drones["d1"].position.x, 40.0)
            self.assertEqual(order.assigned_to, "d1")

    def test_bounds_pair_holds_the_drone_on_the_edge(self) -> None:
        """Operational corners given as a pair must still hold the drone on the edge."""
        corners = (Vec3(50.0, 100.0, 50.0), Vec3(0.0, 0.0, 0.0))
        fences = (
            GeofenceManager(bounds=corners, safety_margin=0.0),
            GeofenceManager(bounds=list(corners), safety_margin=0.0),
        )
        assigned = GeofenceManager(safety_margin=0.0)
        assigned.bounds = corners
        for fence in (*fences, assigned):
            drones = {"d1": DroneState("d1", Vec3(10.0, 10.0, 10.0))}
            order = Task("far", Vec3(500.0, 10.0, 10.0))
            sim = SwarmSimulation(drones, {"far": order}, speed_mps=10.0, geofence=fence)
            for _ in range(6):
                sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 6.0)
            self.assertEqual(drones["d1"].position.x, 50.0)
            self.assertEqual(drones["d1"].position.y, 10.0)
            self.assertFalse(order.completed)

    def test_box_pair_is_not_flown_through(self) -> None:
        """A no-fly box given as two corners must not be flown through."""
        low, high = Vec3(10.0, -5.0, 0.0), Vec3(20.0, 5.0, 40.0)
        box = NoFlyBox(low, high)
        for corners in ((low, high), [low, high]):
            drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            fence = GeofenceManager(zones=[corners], safety_margin=0.0)
            sim = SwarmSimulation(drones, {"go": order}, geofence=fence, speed_mps=10.0)
            for _ in range(4):
                sim.step(dt=1.0)
                self.assertFalse(box.contains(drones["d1"].position, 0.0))
            self.assertFalse(order.completed)
            self.assertGreater(drones["d1"].position.y, 0.0)
            self.assertLess(drones["d1"].position.x, 40.0)
            self.assertEqual(order.assigned_to, "d1")

    def test_bounds_map_holds_the_drone_on_the_edge(self) -> None:
        """Operational corners given as a map must still hold the drone on the edge."""
        high, low = Vec3(50.0, 100.0, 50.0), Vec3(0.0, 0.0, 0.0)
        fences = (
            GeofenceManager(bounds={"min": low, "max": high}, safety_margin=0.0),
            GeofenceManager(bounds={"a": high, "b": low}, safety_margin=0.0),
        )
        assigned = GeofenceManager(safety_margin=0.0)
        assigned.bounds = {"min": low, "max": high}
        for fence in (*fences, assigned):
            drones = {"d1": DroneState("d1", Vec3(10.0, 10.0, 10.0))}
            order = Task("far", Vec3(500.0, 10.0, 10.0))
            sim = SwarmSimulation(drones, {"far": order}, speed_mps=10.0, geofence=fence)
            for _ in range(6):
                sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 6.0)
            self.assertEqual(drones["d1"].position.x, 50.0)
            self.assertEqual(drones["d1"].position.y, 10.0)
            self.assertFalse(order.completed)

    def test_cylinder_numbers_are_not_flown_through(self) -> None:
        """A cylinder given as numbers or a field map must not be flown through."""
        cylinder = NoFlyCylinder(15.0, 0.0, radius=5.0, min_z=0.0, max_z=40.0)
        specs = (
            (15.0, 0.0, 5.0),
            (15.0, 0.0, 5.0, 0.0, 40.0),
            {"center_x": 15.0, "center_y": 0.0, "radius": 5.0, "min_z": 0.0, "max_z": 40.0},
        )
        for spec in specs:
            drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            fence = GeofenceManager(zones=[spec], safety_margin=0.0)
            sim = SwarmSimulation(drones, {"go": order}, geofence=fence, speed_mps=10.0)
            for _ in range(4):
                sim.step(dt=1.0)
                self.assertFalse(cylinder.contains(drones["d1"].position, 0.0))
            self.assertFalse(order.completed)
            self.assertGreater(drones["d1"].position.y, 0.0)
            self.assertLess(drones["d1"].position.x, 40.0)
            self.assertEqual(order.assigned_to, "d1")

    def test_box_corners_are_not_flown_through(self) -> None:
        """A no-fly box given as corners must not be flown through."""
        low, high = Vec3(10.0, -5.0, 0.0), Vec3(20.0, 5.0, 40.0)
        box = NoFlyBox(low, high)
        specs = (
            {"min_corner": low, "max_corner": high},
            {"min_corner": high, "max_corner": low},
            ((10.0, -5.0, 0.0), (20.0, 5.0, 40.0)),
            (10.0, -5.0, 0.0, 20.0, 5.0, 40.0),
        )
        for spec in specs:
            drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            fence = GeofenceManager(zones=[spec], safety_margin=0.0)
            sim = SwarmSimulation(drones, {"go": order}, geofence=fence, speed_mps=10.0)
            for _ in range(4):
                sim.step(dt=1.0)
                self.assertFalse(box.contains(drones["d1"].position, 0.0))
            self.assertFalse(order.completed)
            self.assertGreater(drones["d1"].position.y, 0.0)
            self.assertLess(drones["d1"].position.x, 40.0)
            self.assertEqual(order.assigned_to, "d1")

    def test_bounds_numbers_hold_the_drone_on_the_edge(self) -> None:
        """Operational corners given as numbers must still hold the drone on the edge."""
        specs = (
            (50.0, 100.0, 50.0, 0.0, 0.0, 0.0),
            ((50.0, 100.0, 50.0), (0.0, 0.0, 0.0)),
            [[0.0, 0.0, 0.0], [50.0, 100.0, 50.0]],
            {"min": (0.0, 0.0, 0.0), "max": (50.0, 100.0, 50.0)},
        )
        for bounds in specs:
            drones = {"d1": DroneState("d1", Vec3(10.0, 10.0, 10.0))}
            order = Task("far", Vec3(500.0, 10.0, 10.0))
            fence = GeofenceManager(bounds=bounds, safety_margin=0.0)
            sim = SwarmSimulation(drones, {"far": order}, speed_mps=10.0, geofence=fence)
            for _ in range(6):
                sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 6.0)
            self.assertEqual(drones["d1"].position.x, 50.0)
            self.assertEqual(drones["d1"].position.y, 10.0)
            self.assertFalse(order.completed)

    def test_target_numbers_walk_from_the_current_position(self) -> None:
        """A target given as numbers must be walked from where the drone stands."""
        targets = (
            (40.0, 0.0, 10.0),
            [40.0, 0.0, 10.0],
            {"x": 40.0, "y": 0.0, "z": 10.0},
        )
        for target in targets:
            drones = {
                "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
                "d2": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
            }
            order = Task("go", target)
            sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 1.0)
            self.assertEqual(drones["d1"].position.x, 10.0)
            self.assertEqual(drones["d2"].position.x, 200.0)
            self.assertEqual(order.assigned_to, "d1")
            sim.step(dt=1.0)
            self.assertEqual(drones["d1"].position.x, 20.0)
            self.assertEqual(drones["d2"].position.x, 200.0)

    def test_position_numbers_keep_the_walk(self) -> None:
        """A position given as numbers must keep the walk from that point."""
        positions = (
            (10.0, 0.0, 10.0),
            [10.0, 0.0, 10.0],
            {"x": 10.0, "y": 0.0, "z": 10.0},
        )
        for position in positions:
            drones = {
                "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
                "d2": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
            }
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
            sim.step(dt=1.0)
            self.assertEqual(drones["d1"].position.x, 10.0)
            drones["d1"].position = position
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 2.0)
            self.assertEqual(drones["d1"].position.x, 20.0)
            self.assertEqual(drones["d2"].position.x, 200.0)
            self.assertEqual(order.assigned_to, "d1")

    def test_pending_target_numbers_walk_from_the_current_position(self) -> None:
        """A pending target given as numbers must be walked from where the drone stands."""
        targets = (
            (40.0, 0.0, 10.0),
            [40.0, 0.0, 10.0],
            {"x": 40.0, "y": 0.0, "z": 10.0},
        )
        for target in targets:
            drones = {
                "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
                "d2": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
            }
            mesh = MeshNetwork()
            sim = SwarmSimulation(drones, {}, mesh=mesh, speed_mps=10.0)
            mesh.pending_mission = {"d1": Task("go", target)}
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 1.0)
            self.assertEqual(drones["d1"].position.x, 10.0)
            self.assertEqual(drones["d2"].position.x, 200.0)
            self.assertEqual(sim.tasks["go"].assigned_to, "d1")
            sim.step(dt=1.0)
            self.assertEqual(drones["d1"].position.x, 20.0)
            self.assertEqual(drones["d2"].position.x, 200.0)

    def test_cylinder_center_is_not_flown_through(self) -> None:
        """A cylinder given as a center point and a radius must not be flown through."""
        cylinder = NoFlyCylinder(15.0, 0.0, radius=5.0, min_z=0.0, max_z=40.0)
        specs = (
            {"center": (15.0, 0.0), "radius": 5.0},
            {"center": (15.0, 0.0, 10.0), "radius": 5.0},
            {"center": Vec3(15.0, 0.0, 10.0), "radius": 5.0},
        )
        for spec in specs:
            drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            fence = GeofenceManager(zones=[spec], safety_margin=0.0)
            sim = SwarmSimulation(drones, {"go": order}, geofence=fence, speed_mps=10.0)
            for _ in range(4):
                sim.step(dt=1.0)
                self.assertFalse(cylinder.contains(drones["d1"].position, 0.0))
            self.assertFalse(order.completed)
            self.assertGreater(drones["d1"].position.y, 0.0)
            self.assertLess(drones["d1"].position.x, 40.0)
            self.assertEqual(order.assigned_to, "d1")

    def test_cylinder_pair_is_not_flown_through(self) -> None:
        """A cylinder given as a center and a radius must not be flown through."""
        cylinder = NoFlyCylinder(15.0, 0.0, radius=5.0, min_z=0.0, max_z=40.0)
        specs = (
            ((15.0, 0.0), 5.0),
            ((15.0, 0.0, 10.0), 5.0),
            (Vec3(15.0, 0.0, 10.0), 5.0),
        )
        for spec in specs:
            drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            fence = GeofenceManager(zones=[spec], safety_margin=0.0)
            sim = SwarmSimulation(drones, {"go": order}, geofence=fence, speed_mps=10.0)
            for _ in range(4):
                sim.step(dt=1.0)
                self.assertFalse(cylinder.contains(drones["d1"].position, 0.0))
            self.assertFalse(order.completed)
            self.assertGreater(drones["d1"].position.y, 0.0)
            self.assertLess(drones["d1"].position.x, 40.0)
            self.assertEqual(order.assigned_to, "d1")

    def test_box_center_and_size_is_not_flown_through(self) -> None:
        """A no-fly box given as a center and a size must not be flown through."""
        box = NoFlyBox(Vec3(10.0, -5.0, 0.0), Vec3(20.0, 5.0, 40.0))
        specs = (
            {"center": (15.0, 0.0, 20.0), "size": (10.0, 10.0, 40.0)},
            {"center": Vec3(15.0, 0.0, 20.0), "size": [10.0, 10.0, 40.0]},
        )
        for spec in specs:
            drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            fence = GeofenceManager(zones=[spec], safety_margin=0.0)
            sim = SwarmSimulation(drones, {"go": order}, geofence=fence, speed_mps=10.0)
            for _ in range(4):
                sim.step(dt=1.0)
                self.assertFalse(box.contains(drones["d1"].position, 0.0))
            self.assertFalse(order.completed)
            self.assertGreater(drones["d1"].position.y, 0.0)
            self.assertLess(drones["d1"].position.x, 40.0)
            self.assertEqual(order.assigned_to, "d1")

    def test_bounds_center_and_size_hold_the_drone_on_the_edge(self) -> None:
        """Operational center and size must hold the drone on the edge without pulling it sideways."""
        specs = (
            {"center": (25.0, 50.0, 25.0), "size": (50.0, 100.0, 50.0)},
            {"center": Vec3(25.0, 50.0, 25.0), "size": [50.0, 100.0, 50.0]},
        )
        for bounds in specs:
            drones = {"d1": DroneState("d1", Vec3(10.0, 10.0, 10.0))}
            order = Task("far", Vec3(500.0, 10.0, 10.0))
            fence = GeofenceManager(bounds=bounds, safety_margin=0.0)
            sim = SwarmSimulation(drones, {"far": order}, speed_mps=10.0, geofence=fence)
            for _ in range(6):
                sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 6.0)
            self.assertEqual(drones["d1"].position.x, 50.0)
            self.assertEqual(drones["d1"].position.y, 10.0)
            self.assertFalse(order.completed)

    def test_drone_outside_does_not_walk_away_from_the_order(self) -> None:
        """A drone already past the box must keep walking toward the order."""
        fence = GeofenceManager(
            bounds=GeofenceBounds(Vec3(0.0, 0.0, 0.0), Vec3(50.0, 100.0, 50.0)),
            safety_margin=0.0,
        )
        drones = {
            "near": DroneState("d1", Vec3(10.0, 10.0, 10.0)),
            "far": DroneState("d2", Vec3(200.0, 10.0, 10.0)),
        }
        order = Task("go", Vec3(500.0, 10.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, geofence=fence, speed_mps=10.0)
        sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 1.0)
        self.assertEqual(drones["far"].position.x, 210.0)
        self.assertEqual(drones["far"].position.y, 10.0)
        self.assertEqual(order.assigned_to, "d2")
        self.assertEqual(drones["near"].position.x, 10.0)
        self.assertFalse(order.completed)

    def test_pending_order_reaches_the_drone_filed_under_another_key(self) -> None:
        """An order addressed to a drone must be walked by that drone from where it stands."""
        for key in ("d1", "alpha"):
            drones = {
                "alpha": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
                "d2": DroneState("d2", Vec3(30.0, 20.0, 10.0)),
            }
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            mesh = MeshNetwork()
            sim = SwarmSimulation(drones, {}, mesh=mesh, speed_mps=10.0)
            mesh.pending_mission = {key: order}
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 1.0)
            self.assertEqual(drones["alpha"].position.x, 10.0)
            self.assertEqual(drones["d2"].position.x, 30.0)
            self.assertEqual(order.assigned_to, "d1")
            self.assertEqual(drones["alpha"].active_task_id, "go")
            self.assertFalse(order.completed)

    def test_addressed_order_goes_to_the_closer_namesake(self) -> None:
        """An order for a shared name must be walked by the closer drone of that name."""
        drones = {
            "far": DroneState("d1", Vec3(200.0, 0.0, 10.0)),
            "near": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
        }
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        mesh = MeshNetwork()
        sim = SwarmSimulation(drones, {}, mesh=mesh, speed_mps=10.0)
        mesh.pending_mission = {"d1": order}
        sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 1.0)
        self.assertEqual(drones["near"].position.x, 10.0)
        self.assertEqual(drones["near"].active_task_id, "go")
        self.assertEqual(drones["far"].position.x, 200.0)
        self.assertIsNone(drones["far"].active_task_id)
        self.assertEqual(order.assigned_to, "d1")
        self.assertFalse(order.completed)

    def test_cylinder_center_fields_are_not_flown_through(self) -> None:
        """A cylinder center given as x and y fields must not be flown through."""
        cylinder = NoFlyCylinder(15.0, 0.0, radius=5.0, min_z=0.0, max_z=40.0)
        specs = (
            {"center": {"x": 15.0, "y": 0.0}, "radius": 5.0},
            {"center": {"x": 15.0, "y": 0.0, "z": 10.0}, "radius": 5.0},
        )
        for spec in specs:
            drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            fence = GeofenceManager(zones=[spec], safety_margin=0.0)
            sim = SwarmSimulation(drones, {"go": order}, geofence=fence, speed_mps=10.0)
            for _ in range(4):
                sim.step(dt=1.0)
                self.assertFalse(cylinder.contains(drones["d1"].position, 0.0))
            self.assertFalse(order.completed)
            self.assertGreater(drones["d1"].position.y, 0.0)
            self.assertLess(drones["d1"].position.x, 40.0)
            self.assertEqual(order.assigned_to, "d1")

    def test_box_corner_fields_are_not_flown_through(self) -> None:
        """A no-fly box whose corners are x, y, and z fields must not be flown through."""
        box = NoFlyBox(Vec3(10.0, -5.0, 0.0), Vec3(20.0, 5.0, 40.0))
        low = {"x": 10.0, "y": -5.0, "z": 0.0}
        high = {"x": 20.0, "y": 5.0, "z": 40.0}
        specs = (
            {"min_corner": low, "max_corner": high},
            {"min_corner": high, "max_corner": low},
            (low, high),
        )
        for spec in specs:
            drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            fence = GeofenceManager(zones=[spec], safety_margin=0.0)
            sim = SwarmSimulation(drones, {"go": order}, geofence=fence, speed_mps=10.0)
            for _ in range(4):
                sim.step(dt=1.0)
                self.assertFalse(box.contains(drones["d1"].position, 0.0))
            self.assertFalse(order.completed)
            self.assertGreater(drones["d1"].position.y, 0.0)
            self.assertLess(drones["d1"].position.x, 40.0)
            self.assertEqual(order.assigned_to, "d1")

    def test_cylinder_field_pair_is_not_flown_through(self) -> None:
        """A cylinder given as a field center and a radius must not be flown through."""
        cylinder = NoFlyCylinder(15.0, 0.0, radius=5.0, min_z=0.0, max_z=40.0)
        specs = (
            ({"x": 15.0, "y": 0.0}, 5.0),
            ({"x": 15.0, "y": 0.0, "z": 10.0}, 5.0),
        )
        for spec in specs:
            drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            fence = GeofenceManager(zones=[spec], safety_margin=0.0)
            sim = SwarmSimulation(drones, {"go": order}, geofence=fence, speed_mps=10.0)
            for _ in range(4):
                sim.step(dt=1.0)
                self.assertFalse(cylinder.contains(drones["d1"].position, 0.0))
            self.assertFalse(order.completed)
            self.assertGreater(drones["d1"].position.y, 0.0)
            self.assertLess(drones["d1"].position.x, 40.0)
            self.assertEqual(order.assigned_to, "d1")

    def test_long_step_does_not_walk_past_an_outside_order(self) -> None:
        """A long step must stop on an outside order instead of passing it toward the box."""
        fence = GeofenceManager(
            bounds=GeofenceBounds(Vec3(0.0, 0.0, 0.0), Vec3(50.0, 100.0, 50.0)),
            safety_margin=0.0,
        )
        drones = {"d1": DroneState("d1", Vec3(110.0, 10.0, 10.0))}
        order = Task("go", Vec3(80.0, 10.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, geofence=fence, speed_mps=40.0)
        sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 1.0)
        self.assertEqual(drones["d1"].position.x, 80.0)
        self.assertEqual(drones["d1"].position.y, 10.0)
        self.assertEqual(order.assigned_to, "d1")
        self.assertFalse(order.completed)

    def test_long_step_does_not_walk_past_an_offset_outside_order(self) -> None:
        """A long step must stop on an outside order that is offset from the edge."""
        fence = GeofenceManager(
            bounds=GeofenceBounds(Vec3(0.0, 0.0, 0.0), Vec3(50.0, 100.0, 50.0)),
            safety_margin=0.0,
        )
        drones = {"d1": DroneState("d1", Vec3(200.0, 10.0, 10.0))}
        order = Task("go", Vec3(80.0, 40.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, geofence=fence, speed_mps=200.0)
        sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 1.0)
        self.assertEqual(drones["d1"].position.x, 80.0)
        self.assertEqual(drones["d1"].position.y, 40.0)
        self.assertEqual(order.assigned_to, "d1")
        self.assertFalse(order.completed)

    def test_long_step_around_a_cylinder_reaches_the_outside_order(self) -> None:
        """A long step around a cylinder must still reach an outside order."""
        cylinder = NoFlyCylinder(140.0, 10.0, radius=30.0)
        fence = GeofenceManager(
            bounds=GeofenceBounds(Vec3(0.0, 0.0, 0.0), Vec3(50.0, 100.0, 50.0)),
            zones=[cylinder],
            safety_margin=0.0,
        )
        drones = {"d1": DroneState("d1", Vec3(200.0, 10.0, 10.0))}
        order = Task("go", Vec3(80.0, 10.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, geofence=fence, speed_mps=200.0)
        for _ in range(2):
            sim.step(dt=1.0)
            self.assertFalse(cylinder.contains(drones["d1"].position, 0.0))
        self.assertEqual(sim.sim_time, 2.0)
        self.assertEqual(drones["d1"].position.x, 80.0)
        self.assertEqual(drones["d1"].position.y, 10.0)
        self.assertEqual(order.assigned_to, "d1")
        self.assertFalse(order.completed)

    def test_long_step_around_a_wide_cylinder_reaches_the_outside_order(self) -> None:
        """A long step around a wide cylinder must still reach an outside order."""
        cylinder = NoFlyCylinder(140.0, 10.0, radius=59.0)
        fence = GeofenceManager(
            bounds=GeofenceBounds(Vec3(0.0, 0.0, 0.0), Vec3(50.0, 100.0, 50.0)),
            zones=[cylinder],
            safety_margin=0.0,
        )
        drones = {"d1": DroneState("d1", Vec3(200.0, 10.0, 10.0))}
        order = Task("go", Vec3(80.0, 10.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, geofence=fence, speed_mps=200.0)
        for _ in range(3):
            sim.step(dt=1.0)
            self.assertFalse(cylinder.contains(drones["d1"].position, 0.0))
        self.assertEqual(sim.sim_time, 3.0)
        self.assertEqual(drones["d1"].position.x, 80.0)
        self.assertEqual(drones["d1"].position.y, 10.0)
        self.assertEqual(order.assigned_to, "d1")
        self.assertFalse(order.completed)

    def test_drone_walks_up_to_an_order_inside_a_cylinder(self) -> None:
        """A drone must walk up to a cylinder that holds the order."""
        cylinder = NoFlyCylinder(25.0, 0.0, radius=8.0)
        fence = GeofenceManager(zones=[cylinder], safety_margin=0.0)
        drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
        order = Task("go", Vec3(25.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, geofence=fence, speed_mps=10.0)
        sim.step(dt=1.0)
        sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 2.0)
        self.assertGreater(drones["d1"].position.x, 10.0)
        self.assertEqual(drones["d1"].position.y, 0.0)
        self.assertFalse(cylinder.contains(drones["d1"].position, 0.0))
        self.assertEqual(order.assigned_to, "d1")
        self.assertFalse(order.completed)

    def test_drone_slides_along_a_box_that_holds_the_order(self) -> None:
        """A drone must keep walking along a box toward an order inside it."""
        box = NoFlyBox(Vec3(10.0, -5.0, 0.0), Vec3(30.0, 5.0, 40.0))
        fence = GeofenceManager(zones=[box], safety_margin=0.0)
        drones = {"d1": DroneState("d1", Vec3(0.0, 20.0, 10.0))}
        order = Task("go", Vec3(20.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, geofence=fence, speed_mps=10.0)
        for _ in range(4):
            sim.step(dt=1.0)
            self.assertFalse(box.contains(drones["d1"].position, 0.0))
        self.assertEqual(sim.sim_time, 4.0)
        self.assertLess(drones["d1"].position.distance_to(order.target), 6.0)
        self.assertEqual(order.assigned_to, "d1")
        self.assertFalse(order.completed)

    def test_drone_slides_to_the_nearest_point_on_the_face(self) -> None:
        """A drone on a box face must keep walking to the nearest safe point."""
        box = NoFlyBox(Vec3(10.0, -5.0, 0.0), Vec3(30.0, 5.0, 40.0))
        fence = GeofenceManager(zones=[box], safety_margin=0.0)
        drones = {"d1": DroneState("d1", Vec3(0.0, 20.0, 10.0))}
        order = Task("go", Vec3(20.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, geofence=fence, speed_mps=10.0)
        for _ in range(6):
            sim.step(dt=1.0)
            self.assertFalse(box.contains(drones["d1"].position, 0.0))
        self.assertEqual(sim.sim_time, 6.0)
        self.assertLess(drones["d1"].position.distance_to(order.target), 5.1)
        self.assertEqual(order.assigned_to, "d1")
        self.assertFalse(order.completed)

    def test_drone_descends_along_a_box_that_holds_the_order(self) -> None:
        """A drone on a box face must drop toward an order at another height."""
        box = NoFlyBox(Vec3(10.0, -5.0, 0.0), Vec3(30.0, 5.0, 40.0))
        fence = GeofenceManager(zones=[box], safety_margin=0.0)
        drones = {"d1": DroneState("d1", Vec3(0.0, 20.0, 30.0))}
        order = Task("go", Vec3(20.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, geofence=fence, speed_mps=10.0)
        for _ in range(8):
            sim.step(dt=1.0)
            self.assertFalse(box.contains(drones["d1"].position, 0.0))
        self.assertEqual(sim.sim_time, 8.0)
        self.assertLess(drones["d1"].position.distance_to(order.target), 6.5)
        self.assertEqual(order.assigned_to, "d1")
        self.assertFalse(order.completed)

    def test_drone_leaves_the_roof_of_a_box_that_holds_the_order(self) -> None:
        """A drone above a box must walk to the nearer side of an order inside it."""
        box = NoFlyBox(Vec3(10.0, -5.0, 0.0), Vec3(30.0, 5.0, 40.0))
        fence = GeofenceManager(zones=[box], safety_margin=0.0)
        drones = {"d1": DroneState("d1", Vec3(20.0, 0.0, 50.0))}
        order = Task("go", Vec3(20.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, geofence=fence, speed_mps=10.0)
        for _ in range(12):
            sim.step(dt=1.0)
            self.assertFalse(box.contains(drones["d1"].position, 0.0))
        self.assertEqual(sim.sim_time, 12.0)
        self.assertLess(drones["d1"].position.distance_to(order.target), 10.0)
        self.assertEqual(order.assigned_to, "d1")
        self.assertFalse(order.completed)

    def test_drone_clears_the_margin_on_the_roof(self) -> None:
        """A drone above a box must step past the safety margin and down to the side."""
        box = NoFlyBox(Vec3(10.0, -5.0, 0.0), Vec3(30.0, 5.0, 40.0))
        fence = GeofenceManager(zones=[box], safety_margin=2.0)
        drones = {"d1": DroneState("d1", Vec3(20.0, 0.0, 50.0))}
        order = Task("go", Vec3(20.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, geofence=fence, speed_mps=10.0)
        for _ in range(12):
            sim.step(dt=1.0)
            self.assertFalse(box.contains(drones["d1"].position, 2.0))
        self.assertEqual(sim.sim_time, 12.0)
        self.assertLess(drones["d1"].position.distance_to(order.target), 8.0)
        self.assertEqual(order.assigned_to, "d1")
        self.assertFalse(order.completed)

    def test_drone_leaves_the_cap_of_a_cylinder_that_holds_the_order(self) -> None:
        """A drone above a cylinder must walk to the wall of an order inside it."""
        cylinder = NoFlyCylinder(20.0, 0.0, radius=8.0, min_z=0.0, max_z=40.0)
        fence = GeofenceManager(zones=[cylinder], safety_margin=0.0)
        drones = {"d1": DroneState("d1", Vec3(20.0, 0.0, 50.0))}
        order = Task("go", Vec3(20.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, geofence=fence, speed_mps=10.0)
        for _ in range(12):
            sim.step(dt=1.0)
            self.assertFalse(cylinder.contains(drones["d1"].position, 0.0))
        self.assertEqual(sim.sim_time, 12.0)
        self.assertLess(drones["d1"].position.distance_to(order.target), 10.0)
        self.assertEqual(order.assigned_to, "d1")
        self.assertFalse(order.completed)

    def test_cylinder_floor_numbers_are_not_flown_through(self) -> None:
        """A cylinder given as center, radius, and floor must not be flown through."""
        cylinder = NoFlyCylinder(15.0, 0.0, 5.0, 8.0)
        drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        fence = GeofenceManager(zones=[(15.0, 0.0, 5.0, 8.0)], safety_margin=0.0)
        sim = SwarmSimulation(drones, {"go": order}, geofence=fence, speed_mps=10.0)
        for _ in range(4):
            sim.step(dt=1.0)
            self.assertFalse(cylinder.contains(drones["d1"].position, 0.0))
        self.assertEqual(sim.sim_time, 4.0)
        self.assertFalse(order.completed)
        self.assertGreater(drones["d1"].position.y, 0.0)
        self.assertLess(drones["d1"].position.x, 40.0)
        self.assertEqual(order.assigned_to, "d1")

    def test_cylinder_flat_fields_are_not_flown_through(self) -> None:
        """A cylinder written with x, y, and radius must not be flown through."""
        cylinder = NoFlyCylinder(15.0, 0.0, 5.0, 8.0)
        specs = (
            {"x": 15.0, "y": 0.0, "radius": 5.0, "min_z": 8.0},
            {"x": 15.0, "y": 0.0, "z": 10.0, "radius": 5.0, "min_z": 8.0},
        )
        for spec in specs:
            drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            fence = GeofenceManager(zones=[spec], safety_margin=0.0)
            sim = SwarmSimulation(drones, {"go": order}, geofence=fence, speed_mps=10.0)
            for _ in range(4):
                sim.step(dt=1.0)
                self.assertFalse(cylinder.contains(drones["d1"].position, 0.0))
            self.assertEqual(sim.sim_time, 4.0)
            self.assertFalse(order.completed)
            self.assertGreater(drones["d1"].position.y, 0.0)
            self.assertLess(drones["d1"].position.x, 40.0)
            self.assertEqual(order.assigned_to, "d1")

    def test_box_flat_center_is_not_flown_through(self) -> None:
        """A no-fly box written with x, y, z, and size must not be flown through."""
        box = NoFlyBox(Vec3(10.0, -5.0, 0.0), Vec3(20.0, 5.0, 40.0))
        specs = (
            {"x": 15.0, "y": 0.0, "z": 20.0, "size": [10.0, 10.0, 40.0]},
            {"x": 15.0, "y": 0.0, "z": 20.0, "size": {"x": 10.0, "y": 10.0, "z": 40.0}},
        )
        for spec in specs:
            drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            fence = GeofenceManager(zones=[spec], safety_margin=0.0)
            sim = SwarmSimulation(drones, {"go": order}, geofence=fence, speed_mps=10.0)
            for _ in range(4):
                sim.step(dt=1.0)
                self.assertFalse(box.contains(drones["d1"].position, 0.0))
            self.assertEqual(sim.sim_time, 4.0)
            self.assertFalse(order.completed)
            self.assertGreater(drones["d1"].position.y, 0.0)
            self.assertLess(drones["d1"].position.x, 40.0)
            self.assertEqual(order.assigned_to, "d1")

    def test_flat_bounds_center_holds_the_drone_on_the_edge(self) -> None:
        """Operational x, y, z, and size must hold the drone on the edge."""
        specs = (
            {"x": 25.0, "y": 50.0, "z": 25.0, "size": (50.0, 100.0, 50.0)},
            {"x": 25.0, "y": 50.0, "z": 25.0, "size": {"x": 50.0, "y": 100.0, "z": 50.0}},
        )
        for bounds in specs:
            drones = {"d1": DroneState("d1", Vec3(10.0, 10.0, 10.0))}
            order = Task("far", Vec3(500.0, 10.0, 10.0))
            fence = GeofenceManager(bounds=bounds, safety_margin=0.0)
            sim = SwarmSimulation(drones, {"far": order}, speed_mps=10.0, geofence=fence)
            for _ in range(6):
                sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 6.0)
            self.assertEqual(drones["d1"].position.x, 50.0)
            self.assertEqual(drones["d1"].position.y, 10.0)
            self.assertFalse(order.completed)

    def test_box_flat_corners_are_not_flown_through(self) -> None:
        """A no-fly box written as min and max axes must not be flown through."""
        box = NoFlyBox(Vec3(10.0, -5.0, 0.0), Vec3(20.0, 5.0, 40.0))
        specs = (
            {"min_x": 10.0, "min_y": -5.0, "min_z": 0.0, "max_x": 20.0, "max_y": 5.0, "max_z": 40.0},
            {"min_x": 20.0, "min_y": 5.0, "min_z": 40.0, "max_x": 10.0, "max_y": -5.0, "max_z": 0.0},
        )
        for spec in specs:
            drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            fence = GeofenceManager(zones=[spec], safety_margin=0.0)
            sim = SwarmSimulation(drones, {"go": order}, geofence=fence, speed_mps=10.0)
            for _ in range(4):
                sim.step(dt=1.0)
                self.assertFalse(box.contains(drones["d1"].position, 0.0))
            self.assertEqual(sim.sim_time, 4.0)
            self.assertFalse(order.completed)
            self.assertGreater(drones["d1"].position.y, 0.0)
            self.assertLess(drones["d1"].position.x, 40.0)
            self.assertEqual(order.assigned_to, "d1")

    def test_flat_bounds_axes_hold_the_drone_on_the_edge(self) -> None:
        """Operational min and max axes must hold the drone on the edge."""
        specs = (
            {"min_x": 0.0, "min_y": 0.0, "min_z": 0.0, "max_x": 50.0, "max_y": 100.0, "max_z": 50.0},
            {"min_x": 50.0, "min_y": 100.0, "min_z": 50.0, "max_x": 0.0, "max_y": 0.0, "max_z": 0.0},
        )
        for bounds in specs:
            drones = {"d1": DroneState("d1", Vec3(10.0, 10.0, 10.0))}
            order = Task("far", Vec3(500.0, 10.0, 10.0))
            fence = GeofenceManager(bounds=bounds, safety_margin=0.0)
            sim = SwarmSimulation(drones, {"far": order}, speed_mps=10.0, geofence=fence)
            for _ in range(6):
                sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 6.0)
            self.assertEqual(drones["d1"].position.x, 50.0)
            self.assertEqual(drones["d1"].position.y, 10.0)
            self.assertFalse(order.completed)

    def test_zone_dict_handed_over_is_not_flown_through(self) -> None:
        """A zone dict handed over by itself must not be flown through."""
        box = NoFlyBox(Vec3(10.0, -5.0, 0.0), Vec3(20.0, 5.0, 40.0))
        spec = {"min_x": 10.0, "min_y": -5.0, "min_z": 0.0, "max_x": 20.0, "max_y": 5.0, "max_z": 40.0}
        handed = GeofenceManager(safety_margin=0.0)
        handed.zones = spec
        fences = (GeofenceManager(zones=spec, safety_margin=0.0), handed)
        for fence in fences:
            drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            sim = SwarmSimulation(drones, {"go": order}, geofence=fence, speed_mps=10.0)
            for _ in range(4):
                sim.step(dt=1.0)
                self.assertFalse(box.contains(drones["d1"].position, 0.0))
            self.assertEqual(sim.sim_time, 4.0)
            self.assertFalse(order.completed)
            self.assertGreater(drones["d1"].position.y, 0.0)
            self.assertLess(drones["d1"].position.x, 40.0)
            self.assertEqual(order.assigned_to, "d1")

    def test_number_sequence_handed_over_is_not_flown_through(self) -> None:
        """A box written as six numbers and handed over by itself must not be flown through."""
        box = NoFlyBox(Vec3(10.0, -5.0, 0.0), Vec3(20.0, 5.0, 40.0))
        spec = (10.0, -5.0, 0.0, 20.0, 5.0, 40.0)
        handed = GeofenceManager(safety_margin=0.0)
        handed.zones = [10.0, -5.0, 0.0, 20.0, 5.0, 40.0]
        fences = (GeofenceManager(zones=spec, safety_margin=0.0), handed)
        for fence in fences:
            drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            sim = SwarmSimulation(drones, {"go": order}, geofence=fence, speed_mps=10.0)
            for _ in range(4):
                sim.step(dt=1.0)
                self.assertFalse(box.contains(drones["d1"].position, 0.0))
            self.assertEqual(sim.sim_time, 4.0)
            self.assertFalse(order.completed)
            self.assertGreater(drones["d1"].position.y, 0.0)
            self.assertLess(drones["d1"].position.x, 40.0)
            self.assertEqual(order.assigned_to, "d1")

    def test_cylinder_pair_handed_over_is_not_flown_through(self) -> None:
        """A center and radius handed over by themselves must not be flown through."""
        cylinder = NoFlyCylinder(15.0, 0.0, radius=5.0)
        spec = ((15.0, 0.0), 5.0)
        handed = GeofenceManager(safety_margin=0.0)
        handed.zones = [(15.0, 0.0), 5.0]
        fences = (GeofenceManager(zones=spec, safety_margin=0.0), handed)
        for fence in fences:
            drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            sim = SwarmSimulation(drones, {"go": order}, geofence=fence, speed_mps=10.0)
            for _ in range(4):
                sim.step(dt=1.0)
                self.assertFalse(cylinder.contains(drones["d1"].position, 0.0))
            self.assertEqual(sim.sim_time, 4.0)
            self.assertFalse(order.completed)
            self.assertGreater(drones["d1"].position.y, 0.0)
            self.assertLess(drones["d1"].position.x, 40.0)
            self.assertEqual(order.assigned_to, "d1")

    def test_point_and_radius_handed_over_reaches_the_order(self) -> None:
        """A three-number center and a radius handed over by themselves must reach an outside order."""
        cylinder = NoFlyCylinder(15.0, 0.0, radius=5.0)
        spec = ((15.0, 0.0, 10.0), 5.0)
        handed = GeofenceManager(safety_margin=0.0)
        handed.zones = [(15.0, 0.0, 10.0), 5.0]
        fences = (GeofenceManager(zones=spec, safety_margin=0.0), handed)
        for fence in fences:
            drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
            order = Task("go", Vec3(22.0, 0.0, 10.0))
            sim = SwarmSimulation(drones, {"go": order}, geofence=fence, speed_mps=10.0)
            for _ in range(4):
                sim.step(dt=1.0)
                self.assertFalse(cylinder.contains(drones["d1"].position, 0.0))
            self.assertEqual(sim.sim_time, 4.0)
            self.assertTrue(order.completed)
            self.assertEqual(drones["d1"].position.x, 22.0)
            self.assertEqual(drones["d1"].position.y, 0.0)
            self.assertEqual(order.assigned_to, "d1")

    def test_nofly_box_bounds_hold_the_drone_on_the_edge(self) -> None:
        """Operational bounds given as a no-fly box must hold the drone on the edge."""
        box = NoFlyBox(Vec3(0.0, 0.0, 0.0), Vec3(50.0, 100.0, 50.0))
        handed = GeofenceManager(safety_margin=0.0)
        handed.bounds = box
        fences = (GeofenceManager(bounds=box, safety_margin=0.0), handed)
        for fence in fences:
            drones = {"d1": DroneState("d1", Vec3(10.0, 10.0, 10.0))}
            order = Task("far", Vec3(500.0, 10.0, 10.0))
            sim = SwarmSimulation(drones, {"far": order}, geofence=fence, speed_mps=10.0)
            for _ in range(6):
                sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 6.0)
            self.assertEqual(drones["d1"].position.x, 50.0)
            self.assertEqual(drones["d1"].position.y, 10.0)
            self.assertFalse(order.completed)

    def test_bounds_object_handed_over_is_not_flown_through(self) -> None:
        """An operational box handed over as a zone must not be flown through."""
        box = NoFlyBox(Vec3(10.0, -5.0, 0.0), Vec3(20.0, 5.0, 40.0))
        spec = GeofenceBounds(Vec3(10.0, -5.0, 0.0), Vec3(20.0, 5.0, 40.0))
        handed = GeofenceManager(safety_margin=0.0)
        handed.zones = spec
        fences = (
            GeofenceManager(zones=[spec], safety_margin=0.0),
            handed,
            GeofenceManager(zones=spec, safety_margin=0.0),
        )
        for fence in fences:
            drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            sim = SwarmSimulation(drones, {"go": order}, geofence=fence, speed_mps=10.0)
            for _ in range(4):
                sim.step(dt=1.0)
                self.assertFalse(box.contains(drones["d1"].position, 0.0))
            self.assertEqual(sim.sim_time, 4.0)
            self.assertFalse(order.completed)
            self.assertGreater(drones["d1"].position.y, 0.0)
            self.assertLess(drones["d1"].position.x, 40.0)
            self.assertEqual(order.assigned_to, "d1")

    def test_bare_zone_handed_over_is_not_flown_through(self) -> None:
        """A zone handed over as the fence must not be flown through."""
        cylinder = NoFlyCylinder(15.0, 0.0, radius=5.0, min_z=0.0, max_z=40.0)
        drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, geofence=cylinder, speed_mps=10.0)
        for _ in range(4):
            sim.step(dt=1.0)
            self.assertFalse(cylinder.contains(drones["d1"].position, 0.0))
        self.assertEqual(sim.sim_time, 4.0)
        self.assertFalse(order.completed)
        self.assertGreater(drones["d1"].position.y, 0.0)
        self.assertLess(drones["d1"].position.x, 40.0)
        self.assertEqual(order.assigned_to, "d1")

    def test_zone_list_handed_over_is_not_flown_through(self) -> None:
        """A zone list handed over as the fence must not be flown through."""
        cylinder = NoFlyCylinder(15.0, 0.0, radius=5.0, min_z=0.0, max_z=40.0)
        drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, geofence=[cylinder], speed_mps=10.0)
        for _ in range(4):
            sim.step(dt=1.0)
            self.assertFalse(cylinder.contains(drones["d1"].position, 0.0))
        self.assertEqual(sim.sim_time, 4.0)
        self.assertFalse(order.completed)
        self.assertGreater(drones["d1"].position.y, 0.0)
        self.assertLess(drones["d1"].position.x, 40.0)
        self.assertEqual(order.assigned_to, "d1")

    def test_zone_dict_handed_over_as_the_fence_is_not_flown_through(self) -> None:
        """A cylinder dict handed over as the fence must not be flown through."""
        cylinder = NoFlyCylinder(15.0, 0.0, radius=5.0, min_z=0.0, max_z=40.0)
        spec = {"center_x": 15.0, "center_y": 0.0, "radius": 5.0, "min_z": 0.0, "max_z": 40.0}
        drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, geofence=spec, speed_mps=10.0)
        for _ in range(4):
            sim.step(dt=1.0)
            self.assertFalse(cylinder.contains(drones["d1"].position, 0.0))
        self.assertEqual(sim.sim_time, 4.0)
        self.assertFalse(order.completed)
        self.assertGreater(drones["d1"].position.y, 0.0)
        self.assertLess(drones["d1"].position.x, 40.0)
        self.assertEqual(order.assigned_to, "d1")

    def test_bounds_object_handed_over_as_the_fence_holds_the_edge(self) -> None:
        """Operational bounds handed over as the fence must hold the drone on the edge."""
        box = GeofenceBounds(Vec3(0.0, 0.0, 0.0), Vec3(50.0, 100.0, 50.0))
        drones = {"d1": DroneState("d1", Vec3(10.0, 10.0, 10.0))}
        order = Task("far", Vec3(500.0, 10.0, 10.0))
        sim = SwarmSimulation(drones, {"far": order}, geofence=box, speed_mps=10.0)
        for _ in range(6):
            sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 6.0)
        self.assertEqual(drones["d1"].position.x, 50.0)
        self.assertEqual(drones["d1"].position.y, 10.0)
        self.assertFalse(order.completed)
        handed = SwarmSimulation(
            {"d1": DroneState("d1", Vec3(10.0, 10.0, 10.0))},
            {"far": Task("far", Vec3(500.0, 10.0, 10.0))},
            speed_mps=10.0,
        )
        handed.geofence = box
        for _ in range(6):
            handed.step(dt=1.0)
        self.assertEqual(handed.drones["d1"].position.x, 50.0)
        self.assertEqual(handed.drones["d1"].position.y, 10.0)
        self.assertFalse(handed.tasks["far"].completed)

    def test_bounds_dict_handed_over_as_the_fence_holds_the_edge(self) -> None:
        """Operational axes handed over as the fence must hold the drone on the edge."""
        spec = {"min_x": 0.0, "min_y": 0.0, "min_z": 0.0, "max_x": 50.0, "max_y": 100.0, "max_z": 50.0}
        drones = {"d1": DroneState("d1", Vec3(10.0, 10.0, 10.0))}
        order = Task("far", Vec3(500.0, 10.0, 10.0))
        sim = SwarmSimulation(drones, {"far": order}, geofence=spec, speed_mps=10.0)
        for _ in range(6):
            sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 6.0)
        self.assertEqual(drones["d1"].position.x, 50.0)
        self.assertEqual(drones["d1"].position.y, 10.0)
        self.assertFalse(order.completed)

    def test_zone_set_handed_over_is_not_flown_through(self) -> None:
        """A set of zones handed over as the fence must not be flown through."""
        cylinder = NoFlyCylinder(15.0, 0.0, radius=5.0, min_z=0.0, max_z=40.0)
        drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, geofence={cylinder}, speed_mps=10.0)
        for _ in range(4):
            sim.step(dt=1.0)
            self.assertFalse(cylinder.contains(drones["d1"].position, 0.0))
        self.assertEqual(sim.sim_time, 4.0)
        self.assertFalse(order.completed)
        self.assertGreater(drones["d1"].position.y, 0.0)
        self.assertLess(drones["d1"].position.x, 40.0)
        self.assertEqual(order.assigned_to, "d1")

    def test_frozen_jam_stops_the_walker_and_frees_the_order(self) -> None:
        """A frozenset of jammed names must stop that drone."""
        drones = {
            "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
            "d2": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
        }
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
        sim.step(dt=1.0)
        self.assertEqual(drones["d1"].position.x, 10.0)
        sim.mesh.jammed_nodes = frozenset({"d1"})
        sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 2.0)
        self.assertEqual(sim.mesh.jammed_nodes, {"d1"})
        self.assertEqual(drones["d1"].position.x, 10.0)
        self.assertEqual(order.assigned_to, "d2")
        self.assertEqual(drones["d2"].position.x, 190.0)

    def test_zone_set_stored_on_the_fence_is_not_flown_through(self) -> None:
        """A set of zones stored on the fence must not be flown through."""
        cylinder = NoFlyCylinder(15.0, 0.0, radius=5.0, min_z=0.0, max_z=40.0)
        for zones in ({cylinder}, frozenset({cylinder})):
            drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            fence = GeofenceManager(safety_margin=0.0)
            fence.zones = zones
            sim = SwarmSimulation(drones, {"go": order}, geofence=fence, speed_mps=10.0)
            for _ in range(4):
                sim.step(dt=1.0)
                self.assertFalse(cylinder.contains(drones["d1"].position, 0.0))
            self.assertEqual(sim.sim_time, 4.0)
            self.assertFalse(order.completed)
            self.assertGreater(drones["d1"].position.y, 0.0)
            self.assertLess(drones["d1"].position.x, 40.0)
            self.assertEqual(order.assigned_to, "d1")

    def test_bounds_set_stored_on_the_fence_holds_the_edge(self) -> None:
        """A set of two corners stored as bounds must hold the drone on the edge."""
        pair = {(0.0, 0.0, 0.0), (50.0, 100.0, 50.0)}
        for bounds in (pair, frozenset(pair)):
            handed = GeofenceManager(safety_margin=0.0)
            handed.bounds = bounds
            fences = (GeofenceManager(bounds=bounds, safety_margin=0.0), handed)
            for fence in fences:
                drones = {"d1": DroneState("d1", Vec3(10.0, 10.0, 10.0))}
                order = Task("far", Vec3(500.0, 10.0, 10.0))
                sim = SwarmSimulation(drones, {"far": order}, geofence=fence, speed_mps=10.0)
                for _ in range(6):
                    sim.step(dt=1.0)
                self.assertEqual(sim.sim_time, 6.0)
                self.assertEqual(drones["d1"].position.x, 50.0)
                self.assertEqual(drones["d1"].position.y, 10.0)
                self.assertFalse(order.completed)

    def test_bounds_sequence_stored_as_a_set_holds_the_edge(self) -> None:
        """Six bounds numbers stored as a set must hold the drone on the edge."""
        sixes = (
            (0.0, 0.0, 0.0, 50.0, 100.0, 50.0),
            (50.0, 100.0, 50.0, 0.0, 0.0, 0.0),
        )
        for six in sixes:
            for bounds in ({six}, frozenset({six})):
                handed = GeofenceManager(safety_margin=0.0)
                handed.bounds = bounds
                fences = (GeofenceManager(bounds=bounds, safety_margin=0.0), handed)
                for fence in fences:
                    drones = {"d1": DroneState("d1", Vec3(10.0, 10.0, 10.0))}
                    order = Task("far", Vec3(500.0, 10.0, 10.0))
                    sim = SwarmSimulation(drones, {"far": order}, geofence=fence, speed_mps=10.0)
                    for _ in range(6):
                        sim.step(dt=1.0)
                    self.assertEqual(sim.sim_time, 6.0)
                    self.assertEqual(drones["d1"].position.x, 50.0)
                    self.assertEqual(drones["d1"].position.y, 10.0)
                    self.assertFalse(order.completed)

    def test_bounds_dict_stored_as_a_sequence_holds_the_edge(self) -> None:
        """One bounds dict stored in a sequence must hold the drone on the edge."""
        specs = (
            {"min_x": 0.0, "min_y": 0.0, "min_z": 0.0, "max_x": 50.0, "max_y": 100.0, "max_z": 50.0},
            {"min_x": 50.0, "min_y": 100.0, "min_z": 50.0, "max_x": 0.0, "max_y": 0.0, "max_z": 0.0},
        )
        for spec in specs:
            for bounds in ([spec], (spec,)):
                handed = GeofenceManager(safety_margin=0.0)
                handed.bounds = bounds
                fences = (GeofenceManager(bounds=bounds, safety_margin=0.0), handed)
                for fence in fences:
                    drones = {"d1": DroneState("d1", Vec3(10.0, 10.0, 10.0))}
                    order = Task("far", Vec3(500.0, 10.0, 10.0))
                    sim = SwarmSimulation(drones, {"far": order}, geofence=fence, speed_mps=10.0)
                    for _ in range(6):
                        sim.step(dt=1.0)
                    self.assertEqual(sim.sim_time, 6.0)
                    self.assertEqual(drones["d1"].position.x, 50.0)
                    self.assertEqual(drones["d1"].position.y, 10.0)
                    self.assertFalse(order.completed)

    def test_zone_set_stored_in_a_sequence_is_not_flown_through(self) -> None:
        """A set of zones stored in a sequence must not be flown through."""
        cylinder = NoFlyCylinder(15.0, 0.0, radius=5.0, min_z=0.0, max_z=40.0)
        for zones in ([{cylinder}], ({cylinder},), [frozenset({cylinder})]):
            handed = GeofenceManager(safety_margin=0.0)
            handed.zones = zones
            fences = (GeofenceManager(zones=zones, safety_margin=0.0), handed)
            for fence in fences:
                drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
                order = Task("go", Vec3(40.0, 0.0, 10.0))
                sim = SwarmSimulation(drones, {"go": order}, geofence=fence, speed_mps=10.0)
                for _ in range(4):
                    sim.step(dt=1.0)
                    self.assertFalse(cylinder.contains(drones["d1"].position, 0.0))
                self.assertEqual(sim.sim_time, 4.0)
                self.assertFalse(order.completed)
                self.assertGreater(drones["d1"].position.y, 0.0)
                self.assertLess(drones["d1"].position.x, 40.0)
                self.assertEqual(order.assigned_to, "d1")

    def test_zone_list_stored_in_a_sequence_is_not_flown_through(self) -> None:
        """A list of zones stored in a sequence must not be flown through."""
        cylinder = NoFlyCylinder(15.0, 0.0, radius=5.0, min_z=0.0, max_z=40.0)
        for zones in ([[cylinder]], ((cylinder,),)):
            handed = GeofenceManager(safety_margin=0.0)
            handed.zones = zones
            fences = (GeofenceManager(zones=zones, safety_margin=0.0), handed)
            for fence in fences:
                drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
                order = Task("go", Vec3(40.0, 0.0, 10.0))
                sim = SwarmSimulation(drones, {"go": order}, geofence=fence, speed_mps=10.0)
                for _ in range(4):
                    sim.step(dt=1.0)
                    self.assertFalse(cylinder.contains(drones["d1"].position, 0.0))
                self.assertEqual(sim.sim_time, 4.0)
                self.assertFalse(order.completed)
                self.assertGreater(drones["d1"].position.y, 0.0)
                self.assertLess(drones["d1"].position.x, 40.0)
                self.assertEqual(order.assigned_to, "d1")

    def test_bounds_dict_stored_in_a_nested_sequence_holds_the_edge(self) -> None:
        """A bounds dict stored in a nested sequence must hold the drone on the edge."""
        specs = (
            {"min_x": 0.0, "min_y": 0.0, "min_z": 0.0, "max_x": 50.0, "max_y": 100.0, "max_z": 50.0},
            {"min_x": 50.0, "min_y": 100.0, "min_z": 50.0, "max_x": 0.0, "max_y": 0.0, "max_z": 0.0},
        )
        for spec in specs:
            for bounds in ([[spec]], ((spec,),), [(spec,)]):
                handed = GeofenceManager(safety_margin=0.0)
                handed.bounds = bounds
                fences = (GeofenceManager(bounds=bounds, safety_margin=0.0), handed)
                for fence in fences:
                    drones = {"d1": DroneState("d1", Vec3(10.0, 10.0, 10.0))}
                    order = Task("far", Vec3(500.0, 10.0, 10.0))
                    sim = SwarmSimulation(drones, {"far": order}, geofence=fence, speed_mps=10.0)
                    for _ in range(6):
                        sim.step(dt=1.0)
                    self.assertEqual(sim.sim_time, 6.0)
                    self.assertEqual(drones["d1"].position.x, 50.0)
                    self.assertEqual(drones["d1"].position.y, 10.0)
                    self.assertFalse(order.completed)

    def test_point_stored_in_a_sequence_is_walked(self) -> None:
        """A point stored in a one-item sequence must be walked."""
        points = (
            [(40.0, 0.0, 10.0)],
            ((40.0, 0.0, 10.0),),
            [[40.0, 0.0, 10.0]],
            [{"x": 40.0, "y": 0.0, "z": 10.0}],
        )
        for target in points:
            drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
            order = Task("go", target)
            sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 1.0)
            self.assertEqual(drones["d1"].position.x, 10.0)
            self.assertEqual(drones["d1"].position.y, 0.0)
            self.assertEqual(order.assigned_to, "d1")
            self.assertFalse(order.completed)
        drones = {"d1": DroneState("d1", [(0.0, 0.0, 10.0)])}
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
        sim.step(dt=1.0)
        self.assertEqual(drones["d1"].position.x, 10.0)
        self.assertEqual(drones["d1"].position.y, 0.0)
        self.assertEqual(order.assigned_to, "d1")

    def test_wrapped_corner_holds_the_edge(self) -> None:
        """A corner stored in a one-item sequence must hold the drone on the edge."""
        pairs = (
            ([(0.0, 0.0, 0.0)], [(50.0, 100.0, 50.0)]),
            (({"x": 0.0, "y": 0.0, "z": 0.0},), ({"x": 50.0, "y": 100.0, "z": 50.0},)),
        )
        for bounds in pairs:
            handed = GeofenceManager(safety_margin=0.0)
            handed.bounds = bounds
            fences = (GeofenceManager(bounds=bounds, safety_margin=0.0), handed)
            for fence in fences:
                drones = {"d1": DroneState("d1", Vec3(10.0, 10.0, 10.0))}
                order = Task("far", Vec3(500.0, 10.0, 10.0))
                sim = SwarmSimulation(drones, {"far": order}, geofence=fence, speed_mps=10.0)
                for _ in range(6):
                    sim.step(dt=1.0)
                self.assertEqual(sim.sim_time, 6.0)
                self.assertEqual(drones["d1"].position.x, 50.0)
                self.assertEqual(drones["d1"].position.y, 10.0)
                self.assertFalse(order.completed)
        box = NoFlyBox(Vec3(10.0, -5.0, 0.0), Vec3(20.0, 5.0, 40.0))
        zones = ([(10.0, -5.0, 0.0)], [(20.0, 5.0, 40.0)])
        drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        fence = GeofenceManager(safety_margin=0.0)
        fence.zones = zones
        sim = SwarmSimulation(drones, {"go": order}, geofence=fence, speed_mps=10.0)
        for _ in range(4):
            sim.step(dt=1.0)
            self.assertFalse(box.contains(drones["d1"].position, 0.0))
        self.assertFalse(order.completed)
        self.assertLess(drones["d1"].position.x, 40.0)

    def test_wrapped_center_is_not_flown_through(self) -> None:
        """A cylinder center stored in a one-item sequence must not be flown through."""
        cylinder = NoFlyCylinder(15.0, 0.0, radius=5.0, min_z=0.0, max_z=40.0)
        centers = ([(15.0, 0.0)], [(15.0, 0.0, 10.0)], [{"x": 15.0, "y": 0.0}])
        for center in centers:
            spec = {"center": center, "radius": 5.0, "min_z": 0.0, "max_z": 40.0}
            handed = GeofenceManager(safety_margin=0.0)
            handed.zones = spec
            fences = (GeofenceManager(zones=spec, safety_margin=0.0), handed)
            for fence in fences:
                drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
                order = Task("go", Vec3(40.0, 0.0, 10.0))
                sim = SwarmSimulation(drones, {"go": order}, geofence=fence, speed_mps=10.0)
                for _ in range(4):
                    sim.step(dt=1.0)
                    self.assertFalse(cylinder.contains(drones["d1"].position, 0.0))
                self.assertEqual(sim.sim_time, 4.0)
                self.assertFalse(order.completed)
                self.assertGreater(drones["d1"].position.y, 0.0)
                self.assertLess(drones["d1"].position.x, 40.0)
                self.assertEqual(order.assigned_to, "d1")

    def test_wrapped_radius_is_not_flown_through(self) -> None:
        """A cylinder radius stored in a one-item sequence must not be flown through."""
        cylinder = NoFlyCylinder(15.0, 0.0, radius=5.0, min_z=0.0, max_z=40.0)
        specs = (
            {"center_x": 15.0, "center_y": 0.0, "radius": [5.0], "min_z": 0.0, "max_z": 40.0},
            {"center_x": 15.0, "center_y": 0.0, "radius": (5.0,), "min_z": 0.0, "max_z": 40.0},
            {"center_x": 15.0, "center_y": 0.0, "radius": 5.0, "min_z": [0.0], "max_z": [40.0]},
        )
        for spec in specs:
            handed = GeofenceManager(safety_margin=0.0)
            handed.zones = spec
            fences = (GeofenceManager(zones=spec, safety_margin=0.0), handed)
            for fence in fences:
                drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
                order = Task("go", Vec3(40.0, 0.0, 10.0))
                sim = SwarmSimulation(drones, {"go": order}, geofence=fence, speed_mps=10.0)
                for _ in range(4):
                    sim.step(dt=1.0)
                    self.assertFalse(cylinder.contains(drones["d1"].position, 0.0))
                self.assertEqual(sim.sim_time, 4.0)
                self.assertFalse(order.completed)
                self.assertGreater(drones["d1"].position.y, 0.0)
                self.assertLess(drones["d1"].position.x, 40.0)
                self.assertEqual(order.assigned_to, "d1")

    def test_wrapped_pair_radius_is_not_flown_through(self) -> None:
        """A pair radius stored in a one-item sequence must not be flown through."""
        cylinder = NoFlyCylinder(15.0, 0.0, radius=5.0, min_z=0.0, max_z=40.0)
        for zones in ([((15.0, 0.0), [5.0])], [((15.0, 0.0), (5.0,))]):
            handed = GeofenceManager(safety_margin=0.0)
            handed.zones = zones
            fences = (GeofenceManager(zones=zones, safety_margin=0.0), handed)
            for fence in fences:
                drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
                order = Task("go", Vec3(40.0, 0.0, 10.0))
                sim = SwarmSimulation(drones, {"go": order}, geofence=fence, speed_mps=10.0)
                for _ in range(4):
                    sim.step(dt=1.0)
                    self.assertFalse(cylinder.contains(drones["d1"].position, 0.0))
                self.assertEqual(sim.sim_time, 4.0)
                self.assertFalse(order.completed)
                self.assertGreater(drones["d1"].position.y, 0.0)
                self.assertLess(drones["d1"].position.x, 40.0)
                self.assertEqual(order.assigned_to, "d1")

    def test_wrapped_sequence_radius_is_not_flown_through(self) -> None:
        """A cylinder sequence with a wrapped number must not be flown through."""
        cylinder = NoFlyCylinder(15.0, 0.0, radius=5.0, min_z=0.0, max_z=40.0)
        sequences = (
            [(15.0, 0.0, [5.0], 0.0, 40.0)],
            [(15.0, 0.0, (5.0,), 0.0, 40.0)],
            [(15.0, 0.0, 5.0, [0.0], 40.0)],
            [(15.0, 0.0, [5.0], 0.0)],
            [(15.0, 0.0, [5.0])],
        )
        for zones in sequences:
            handed = GeofenceManager(safety_margin=0.0)
            handed.zones = zones
            fences = (GeofenceManager(zones=zones, safety_margin=0.0), handed)
            for fence in fences:
                drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
                order = Task("go", Vec3(40.0, 0.0, 10.0))
                sim = SwarmSimulation(drones, {"go": order}, geofence=fence, speed_mps=10.0)
                for _ in range(4):
                    sim.step(dt=1.0)
                    self.assertFalse(cylinder.contains(drones["d1"].position, 0.0))
                self.assertEqual(sim.sim_time, 4.0)
                self.assertFalse(order.completed)
                self.assertGreater(drones["d1"].position.y, 0.0)
                self.assertLess(drones["d1"].position.x, 40.0)
                self.assertEqual(order.assigned_to, "d1")

    def test_wrapped_box_sequence_is_not_flown_through(self) -> None:
        """A box sequence with a wrapped number must not be flown through."""
        box = NoFlyBox(Vec3(10.0, -5.0, 0.0), Vec3(20.0, 5.0, 40.0))
        sequences = (
            [(10.0, -5.0, 0.0, 20.0, [5.0], 40.0)],
            [(10.0, -5.0, 0.0, 20.0, (5.0,), 40.0)],
            [([10.0], -5.0, 0.0, 20.0, 5.0, 40.0)],
        )
        for zones in sequences:
            handed = GeofenceManager(safety_margin=0.0)
            handed.zones = zones
            fences = (GeofenceManager(zones=zones, safety_margin=0.0), handed)
            for fence in fences:
                drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
                order = Task("go", Vec3(40.0, 0.0, 10.0))
                sim = SwarmSimulation(drones, {"go": order}, geofence=fence, speed_mps=10.0)
                for _ in range(4):
                    sim.step(dt=1.0)
                    self.assertFalse(box.contains(drones["d1"].position, 0.0))
                self.assertEqual(sim.sim_time, 4.0)
                self.assertFalse(order.completed)
                self.assertGreater(drones["d1"].position.y, 0.0)
                self.assertLess(drones["d1"].position.x, 40.0)
                self.assertEqual(order.assigned_to, "d1")

    def test_wrapped_bounds_sequence_holds_the_edge(self) -> None:
        """A bounds sequence with a wrapped number must hold the drone on the edge."""
        sequences = (
            (0.0, 0.0, 0.0, 50.0, [100.0], 50.0),
            (0.0, 0.0, 0.0, 50.0, (100.0,), 50.0),
            ([0.0], 0.0, 0.0, 50.0, 100.0, 50.0),
            (50.0, [100.0], 50.0, 0.0, 0.0, 0.0),
        )
        for bounds in sequences:
            handed = GeofenceManager(safety_margin=0.0)
            handed.bounds = bounds
            fences = (GeofenceManager(bounds=bounds, safety_margin=0.0), handed)
            for fence in fences:
                drones = {"d1": DroneState("d1", Vec3(10.0, 10.0, 10.0))}
                order = Task("far", Vec3(500.0, 10.0, 10.0))
                sim = SwarmSimulation(drones, {"far": order}, geofence=fence, speed_mps=10.0)
                for _ in range(6):
                    sim.step(dt=1.0)
                self.assertEqual(sim.sim_time, 6.0)
                self.assertEqual(drones["d1"].position.x, 50.0)
                self.assertEqual(drones["d1"].position.y, 10.0)
                self.assertFalse(order.completed)

    def test_wrapped_bounds_axis_holds_the_edge(self) -> None:
        """A bounds axis stored in a one-item sequence must hold the drone on the edge."""
        specs = (
            {"min_x": 0.0, "min_y": 0.0, "min_z": 0.0, "max_x": [50.0], "max_y": 100.0, "max_z": 50.0},
            {"min_x": 0.0, "min_y": 0.0, "min_z": 0.0, "max_x": (50.0,), "max_y": 100.0, "max_z": 50.0},
            {"min_x": [0.0], "min_y": 0.0, "min_z": 0.0, "max_x": 50.0, "max_y": 100.0, "max_z": 50.0},
            {"min_x": 50.0, "min_y": 100.0, "min_z": 50.0, "max_x": [0.0], "max_y": 0.0, "max_z": 0.0},
        )
        for bounds in specs:
            handed = GeofenceManager(safety_margin=0.0)
            handed.bounds = bounds
            fences = (GeofenceManager(bounds=bounds, safety_margin=0.0), handed)
            for fence in fences:
                drones = {"d1": DroneState("d1", Vec3(10.0, 10.0, 10.0))}
                order = Task("far", Vec3(500.0, 10.0, 10.0))
                sim = SwarmSimulation(drones, {"far": order}, geofence=fence, speed_mps=10.0)
                for _ in range(6):
                    sim.step(dt=1.0)
                self.assertEqual(sim.sim_time, 6.0)
                self.assertEqual(drones["d1"].position.x, 50.0)
                self.assertEqual(drones["d1"].position.y, 10.0)
                self.assertFalse(order.completed)

    def test_wrapped_size_component_is_not_flown_through(self) -> None:
        """A box size with a wrapped component must not be flown through."""
        box = NoFlyBox(Vec3(10.0, -5.0, 0.0), Vec3(20.0, 5.0, 40.0))
        zones_list = (
            [{"center": (15.0, 0.0, 10.0), "size": ([10.0], 10.0, 40.0)}],
            [{"center": (15.0, 0.0, 10.0), "size": ((10.0,), 10.0, 40.0)}],
            [{"center": (15.0, 0.0, 10.0), "size": (10.0, [10.0], 40.0)}],
        )
        for zones in zones_list:
            handed = GeofenceManager(safety_margin=0.0)
            handed.zones = zones
            fences = (GeofenceManager(zones=zones, safety_margin=0.0), handed)
            for fence in fences:
                drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
                order = Task("go", Vec3(40.0, 0.0, 10.0))
                sim = SwarmSimulation(drones, {"go": order}, geofence=fence, speed_mps=10.0)
                for _ in range(4):
                    sim.step(dt=1.0)
                    self.assertFalse(box.contains(drones["d1"].position, 0.0))
                self.assertEqual(sim.sim_time, 4.0)
                self.assertFalse(order.completed)
                self.assertGreater(drones["d1"].position.y, 0.0)
                self.assertLess(drones["d1"].position.x, 40.0)
                self.assertEqual(order.assigned_to, "d1")

    def test_wrapped_center_component_is_not_flown_through(self) -> None:
        """A cylinder center with a wrapped component must not be flown through."""
        cylinder = NoFlyCylinder(15.0, 0.0, radius=5.0, min_z=0.0, max_z=40.0)
        zones_list = (
            [{"center": ([15.0], 0.0), "radius": 5.0, "min_z": 0.0, "max_z": 40.0}],
            [{"center": ((15.0,), 0.0), "radius": 5.0, "min_z": 0.0, "max_z": 40.0}],
            [{"center": ([15.0], 0.0, 10.0), "radius": 5.0, "min_z": 0.0, "max_z": 40.0}],
        )
        for zones in zones_list:
            handed = GeofenceManager(safety_margin=0.0)
            handed.zones = zones
            fences = (GeofenceManager(zones=zones, safety_margin=0.0), handed)
            for fence in fences:
                drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
                order = Task("go", Vec3(40.0, 0.0, 10.0))
                sim = SwarmSimulation(drones, {"go": order}, geofence=fence, speed_mps=10.0)
                for _ in range(4):
                    sim.step(dt=1.0)
                    self.assertFalse(cylinder.contains(drones["d1"].position, 0.0))
                self.assertEqual(sim.sim_time, 4.0)
                self.assertFalse(order.completed)
                self.assertGreater(drones["d1"].position.y, 0.0)
                self.assertLess(drones["d1"].position.x, 40.0)
                self.assertEqual(order.assigned_to, "d1")

    def test_wrapped_target_component_is_walked(self) -> None:
        """A target component stored in a one-item sequence must be walked."""
        points = (
            ([40.0], 0.0, 10.0),
            ((40.0,), 0.0, 10.0),
            (40.0, [0.0], 10.0),
        )
        for target in points:
            drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
            order = Task("go", target)
            sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 1.0)
            self.assertEqual(drones["d1"].position.x, 10.0)
            self.assertEqual(drones["d1"].position.y, 0.0)
            self.assertEqual(order.assigned_to, "d1")
            self.assertFalse(order.completed)

    def test_wrapped_target_field_is_walked(self) -> None:
        """A target field stored in a one-item sequence must be walked."""
        points = (
            {"x": [40.0], "y": 0.0, "z": 10.0},
            {"x": (40.0,), "y": 0.0, "z": 10.0},
            {"x": 40.0, "y": [0.0], "z": 10.0},
        )
        for target in points:
            drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
            order = Task("go", target)
            sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 1.0)
            self.assertEqual(drones["d1"].position.x, 10.0)
            self.assertEqual(drones["d1"].position.y, 0.0)
            self.assertEqual(order.assigned_to, "d1")
            self.assertFalse(order.completed)

    def test_wrapped_box_center_field_is_not_flown_through(self) -> None:
        """A box center field stored in a one-item sequence must not be flown through."""
        box = NoFlyBox(Vec3(10.0, -5.0, 0.0), Vec3(20.0, 5.0, 40.0))
        zones_list = (
            [{"center": {"x": [15.0], "y": 0.0, "z": 10.0}, "size": (10.0, 10.0, 40.0)}],
            [{"center": {"x": (15.0,), "y": 0.0, "z": 10.0}, "size": (10.0, 10.0, 40.0)}],
            [{"center": {"x": 15.0, "y": [0.0], "z": 10.0}, "size": (10.0, 10.0, 40.0)}],
        )
        for zones in zones_list:
            handed = GeofenceManager(safety_margin=0.0)
            handed.zones = zones
            fences = (GeofenceManager(zones=zones, safety_margin=0.0), handed)
            for fence in fences:
                drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
                order = Task("go", Vec3(40.0, 0.0, 10.0))
                sim = SwarmSimulation(drones, {"go": order}, geofence=fence, speed_mps=10.0)
                for _ in range(4):
                    sim.step(dt=1.0)
                    self.assertFalse(box.contains(drones["d1"].position, 0.0))
                self.assertEqual(sim.sim_time, 4.0)
                self.assertFalse(order.completed)
                self.assertGreater(drones["d1"].position.y, 0.0)
                self.assertLess(drones["d1"].position.x, 40.0)
                self.assertEqual(order.assigned_to, "d1")

    def test_wrapped_cylinder_center_field_is_not_flown_through(self) -> None:
        """A cylinder center field stored in a one-item sequence must not be flown through."""
        cylinder = NoFlyCylinder(15.0, 0.0, radius=5.0, min_z=0.0, max_z=40.0)
        zones_list = (
            [{"center": {"x": [15.0], "y": 0.0}, "radius": 5.0, "min_z": 0.0, "max_z": 40.0}],
            [{"center": {"x": (15.0,), "y": 0.0}, "radius": 5.0, "min_z": 0.0, "max_z": 40.0}],
            [{"center": {"x": 15.0, "y": [0.0]}, "radius": 5.0, "min_z": 0.0, "max_z": 40.0}],
            [{"center": {"x": 15.0, "y": 0.0, "z": [10.0]}, "radius": 5.0, "min_z": 0.0, "max_z": 40.0}],
        )
        for zones in zones_list:
            handed = GeofenceManager(safety_margin=0.0)
            handed.zones = zones
            fences = (GeofenceManager(zones=zones, safety_margin=0.0), handed)
            for fence in fences:
                drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
                order = Task("go", Vec3(40.0, 0.0, 10.0))
                sim = SwarmSimulation(drones, {"go": order}, geofence=fence, speed_mps=10.0)
                for _ in range(4):
                    sim.step(dt=1.0)
                    self.assertFalse(cylinder.contains(drones["d1"].position, 0.0))
                self.assertEqual(sim.sim_time, 4.0)
                self.assertFalse(order.completed)
                self.assertGreater(drones["d1"].position.y, 0.0)
                self.assertLess(drones["d1"].position.x, 40.0)
                self.assertEqual(order.assigned_to, "d1")

    def test_wrapped_safety_margin_is_not_crossed(self) -> None:
        """A safety margin stored in a one-item sequence must not be crossed."""
        cylinder = NoFlyCylinder(15.0, 0.0, radius=5.0, min_z=0.0, max_z=40.0)
        for margin in ([2.0], (2.0,)):
            handed = GeofenceManager(zones=[cylinder], safety_margin=0.0)
            handed.safety_margin = margin
            fences = (GeofenceManager(zones=[cylinder], safety_margin=margin), handed)
            for fence in fences:
                drones = {"d1": DroneState("d1", Vec3(0.0, 6.0, 10.0))}
                order = Task("go", Vec3(30.0, 6.0, 10.0))
                sim = SwarmSimulation(drones, {"go": order}, geofence=fence, speed_mps=10.0)
                previous = Vec3(0.0, 6.0, 10.0)
                for _ in range(4):
                    sim.step(dt=1.0)
                    position = drones["d1"].position
                    self.assertFalse(cylinder.intersects_segment(previous, position, 2.0))
                    previous = Vec3(position.x, position.y, position.z)
                self.assertEqual(sim.sim_time, 4.0)
                self.assertTrue(order.completed)
                self.assertEqual(order.assigned_to, "d1")

    def test_wrapped_priority_is_walked(self) -> None:
        """An order priority stored in a one-item sequence must be walked."""
        for name, priority in (("list", [1]), ("tuple", (1,))):
            with self.subTest(representation=name):
                drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
                order = Task("go", Vec3(40.0, 0.0, 10.0), priority=priority)
                sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
                sim.step(dt=1.0)
                self.assertEqual(sim.sim_time, 1.0)
                self.assertEqual(drones["d1"].position.x, 10.0)
                self.assertEqual(drones["d1"].position.y, 0.0)
                self.assertEqual(order.assigned_to, "d1")
                self.assertFalse(order.completed)
        drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
        low = Task("low", Vec3(40.0, 0.0, 10.0), priority=1)
        sim = SwarmSimulation(drones, {"low": low}, speed_mps=10.0)
        sim.step(dt=1.0)
        high = Task("high", Vec3(0.0, 40.0, 10.0), priority=[5])
        sim.tasks["high"] = high
        sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 2.0)
        self.assertIsNone(low.assigned_to)
        self.assertEqual(high.assigned_to, "d1")
        self.assertGreater(drones["d1"].position.y, 0.0)
        self.assertLess(drones["d1"].position.x, 10.0)

    def test_wrapped_battery_is_walked(self) -> None:
        """A battery stored in a one-item sequence must still walk the order."""
        for name, battery in (("list", [50]), ("tuple", (50,))):
            with self.subTest(representation=name):
                drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
                drones["d1"].battery = battery
                order = Task("go", Vec3(40.0, 0.0, 10.0))
                sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
                sim.step(dt=1.0)
                self.assertEqual(sim.sim_time, 1.0)
                self.assertEqual(drones["d1"].position.x, 10.0)
                self.assertEqual(drones["d1"].position.y, 0.0)
                self.assertEqual(order.assigned_to, "d1")
                self.assertFalse(order.completed)
                self.assertLess(drones["d1"].battery, 50.0)

    def test_wrapped_speed_is_walked(self) -> None:
        """A speed stored in a one-item sequence must still walk the order."""
        for name, speed in (("list", [10.0]), ("tuple", (10.0,))):
            with self.subTest(representation=name):
                drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
                order = Task("go", Vec3(40.0, 0.0, 10.0))
                sim = SwarmSimulation(drones, {"go": order}, speed_mps=speed)
                sim.step(dt=1.0)
                self.assertEqual(sim.sim_time, 1.0)
                self.assertEqual(drones["d1"].position.x, 10.0)
                self.assertEqual(drones["d1"].position.y, 0.0)
                self.assertEqual(order.assigned_to, "d1")
                self.assertFalse(order.completed)
        drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
        sim.speed_mps = [10.0]
        sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 1.0)
        self.assertEqual(drones["d1"].position.x, 10.0)
        self.assertEqual(order.assigned_to, "d1")
        drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
        sim = SwarmSimulation(drones, {}, speed_mps=[-1.0])
        with self.assertRaises(ValueError):
            sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 0.0)
        self.assertEqual(drones["d1"].position.x, 0.0)

    def test_wrapped_duration_is_walked(self) -> None:
        """A step duration stored in a one-item sequence must still walk the order."""
        for name, dt in (("list", [1.0]), ("tuple", (1.0,))):
            with self.subTest(representation=name):
                drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
                order = Task("go", Vec3(40.0, 0.0, 10.0))
                sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
                sim.step(dt=dt)
                self.assertEqual(sim.sim_time, 1.0)
                self.assertEqual(drones["d1"].position.x, 10.0)
                self.assertEqual(drones["d1"].position.y, 0.0)
                self.assertEqual(order.assigned_to, "d1")
                self.assertFalse(order.completed)
        drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
        sim = SwarmSimulation(drones, {})
        with self.assertRaises(ValueError):
            sim.step(dt=[-1.0])
        self.assertEqual(sim.sim_time, 0.0)
        self.assertEqual(drones["d1"].position.x, 0.0)

    def test_wrapped_heartbeat_is_walked(self) -> None:
        """A heartbeat timeout stored in a one-item sequence must still walk the order."""
        for timeout in ([3.0], (3.0,)):
            drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            sim = SwarmSimulation(
                drones,
                {"go": order},
                speed_mps=10.0,
                coordinator=SwarmCoordinator(heartbeat_timeout=timeout),
            )
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 1.0)
            self.assertEqual(drones["d1"].position.x, 10.0)
            self.assertEqual(drones["d1"].position.y, 0.0)
            self.assertEqual(order.assigned_to, "d1")
            self.assertFalse(order.completed)
        drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
        sim.coordinator.heartbeat_timeout = [3.0]
        sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 1.0)
        self.assertEqual(drones["d1"].position.x, 10.0)
        self.assertEqual(order.assigned_to, "d1")
        drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
        sim = SwarmSimulation(
            drones,
            {},
            coordinator=SwarmCoordinator(heartbeat_timeout=[-1.0]),
        )
        with self.assertRaises(ValueError):
            sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 0.0)
        self.assertEqual(drones["d1"].position.x, 0.0)

    def test_wrapped_stale_heartbeat_loses_the_order(self) -> None:
        """A stale heartbeat stored in a one-item sequence must lose the order."""
        for beat in ([-100.0], (-100.0,)):
            drones = {
                "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
                "d2": DroneState("d2", Vec3(30.0, 0.0, 10.0)),
            }
            tasks = {"t1": Task("t1", Vec3(15.0, 0.0, 10.0))}
            sim = SwarmSimulation(
                drones,
                tasks,
                coordinator=SwarmCoordinator(heartbeat_timeout=0.5),
                speed_mps=2.0,
            )
            sim.step(dt=1.0)
            assignee = tasks["t1"].assigned_to
            self.assertIsNotNone(assignee)
            other = "d2" if assignee == "d1" else "d1"
            held = drones[assignee].position.x
            drones[assignee].last_heartbeat = beat
            drones[assignee].alive = True
            drones[assignee].battery = 5.0
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 2.0)
            self.assertEqual(tasks["t1"].assigned_to, other)
            self.assertIsNone(drones[assignee].active_task_id)
            self.assertEqual(drones[assignee].position.x, held)

    def test_wrapped_comm_range_discovers_neighbors(self) -> None:
        """A comm range stored in a one-item sequence must still find a neighbor."""
        for span in ([100.0], (100.0,)):
            drones = {
                "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
                "d2": DroneState("d2", Vec3(90.0, 0.0, 10.0)),
                "d3": DroneState("d3", Vec3(500.0, 0.0, 10.0)),
            }
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            sim = SwarmSimulation(
                drones,
                {"go": order},
                speed_mps=10.0,
                mesh=MeshNetwork(comm_range=span, packet_loss=0.0),
            )
            sim.step(dt=1.0)
            self.assertEqual(drones["d1"].neighbors, {"d2"})
            self.assertEqual(drones["d2"].neighbors, {"d1"})
            self.assertEqual(drones["d3"].neighbors, set())
            self.assertEqual(drones["d1"].position.x, 10.0)
            self.assertEqual(order.assigned_to, "d1")
        drones = {
            "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
            "d2": DroneState("d2", Vec3(90.0, 0.0, 10.0)),
        }
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
        sim.mesh.comm_range = [100.0]
        sim.step(dt=1.0)
        self.assertEqual(drones["d1"].neighbors, {"d2"})
        self.assertEqual(drones["d1"].position.x, 10.0)
        self.assertEqual(order.assigned_to, "d1")

    def test_wrapped_packet_loss_drops_the_link(self) -> None:
        """A packet loss stored in a one-item sequence must still drop the link."""
        for loss in ([1.0], (1.0,)):
            drones = {
                "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
                "d2": DroneState("d2", Vec3(90.0, 0.0, 10.0)),
            }
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            sim = SwarmSimulation(
                drones,
                {"go": order},
                speed_mps=10.0,
                mesh=MeshNetwork(comm_range=100.0, packet_loss=loss, seed=1),
            )
            sim.step(dt=1.0)
            self.assertEqual(drones["d1"].neighbors, set())
            self.assertEqual(drones["d2"].neighbors, set())
            self.assertEqual(drones["d1"].position.x, 10.0)
            self.assertEqual(drones["d2"].position.x, 90.0)
            self.assertEqual(order.assigned_to, "d1")
        drones = {
            "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
            "d2": DroneState("d2", Vec3(90.0, 0.0, 10.0)),
        }
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
        sim.mesh.packet_loss = [1.0]
        sim.step(dt=1.0)
        self.assertEqual(drones["d1"].neighbors, set())
        self.assertEqual(drones["d1"].position.x, 10.0)
        self.assertEqual(drones["d2"].position.x, 90.0)
        self.assertEqual(order.assigned_to, "d1")

    def test_wrapped_position_component_is_walked(self) -> None:
        """A position component stored in a one-item sequence must still be walked."""
        for along in ([0.0], (0.0,)):
            drones = {"d1": DroneState("d1", Vec3(along, 0.0, 10.0))}
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 1.0)
            self.assertEqual(drones["d1"].position.x, 10.0)
            self.assertEqual(drones["d1"].position.y, 0.0)
            self.assertEqual(drones["d1"].position.z, 10.0)
            self.assertEqual(order.assigned_to, "d1")
            self.assertFalse(order.completed)

    def test_wrapped_alive_flag_is_walked(self) -> None:
        """An alive flag stored in a one-item sequence must still walk the order."""
        for flag in ([True], (True,)):
            drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0), alive=flag)}
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 1.0)
            self.assertEqual(drones["d1"].position.x, 10.0)
            self.assertEqual(order.assigned_to, "d1")
            self.assertIs(drones["d1"].alive, True)
        drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
        drones["d1"].alive = [True]
        sim.step(dt=1.0)
        self.assertEqual(drones["d1"].position.x, 10.0)
        self.assertEqual(order.assigned_to, "d1")
        self.assertIs(drones["d1"].alive, True)

    def test_wrapped_completed_flag_holds_the_vehicle(self) -> None:
        """A completed flag stored in a one-item sequence must hold the vehicle."""
        for flag in ([True], (True,)):
            drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
            order = Task("go", Vec3(40.0, 0.0, 10.0), completed=flag)
            sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 1.0)
            self.assertEqual(drones["d1"].position.x, 0.0)
            self.assertIsNone(order.assigned_to)
            self.assertIs(order.completed, True)
        drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
        sim.step(dt=1.0)
        self.assertEqual(drones["d1"].position.x, 10.0)
        order.completed = [True]
        sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 2.0)
        self.assertEqual(drones["d1"].position.x, 10.0)
        self.assertIs(order.completed, True)

    def test_wrapped_clock_is_walked(self) -> None:
        """A simulation clock stored in a one-item sequence must still walk the order."""
        for clock in ([0.0], (0.0,)):
            drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
            sim.sim_time = clock
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 1.0)
            self.assertEqual(drones["d1"].position.x, 10.0)
            self.assertEqual(order.assigned_to, "d1")
            self.assertFalse(order.completed)

    def test_wrapped_order_id_is_walked(self) -> None:
        """An order id stored in a one-item sequence must still walk the order."""
        for name in (["go"], ("go",)):
            drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
            order = Task(name, Vec3(40.0, 0.0, 10.0))
            sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 1.0)
            self.assertEqual(order.task_id, "go")
            self.assertEqual(drones["d1"].position.x, 10.0)
            self.assertEqual(order.assigned_to, "d1")
            self.assertFalse(order.completed)
        drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
        order.task_id = ["go"]
        sim.step(dt=1.0)
        self.assertEqual(order.task_id, "go")
        self.assertEqual(drones["d1"].position.x, 10.0)
        self.assertEqual(order.assigned_to, "d1")

    def test_wrapped_mesh_seed_is_walked(self) -> None:
        """A mesh seed stored in a one-item sequence must still walk the order."""
        for seed in ([1], (1,)):
            drones = {
                "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
                "d2": DroneState("d2", Vec3(90.0, 0.0, 10.0)),
            }
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            mesh = MeshNetwork(comm_range=100.0, packet_loss=0.0, seed=seed)
            sim = SwarmSimulation(drones, {"go": order}, mesh=mesh, speed_mps=10.0)
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 1.0)
            self.assertEqual(drones["d1"].neighbors, {"d2"})
            self.assertEqual(drones["d1"].position.x, 10.0)
            self.assertEqual(order.assigned_to, "d1")
            self.assertFalse(order.completed)

    def test_wrapped_pending_name_retargets(self) -> None:
        """An order addressed in a one-item sequence must turn from the current position."""
        drones = {
            "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
            "d2": DroneState("d2", Vec3(10.0, 0.0, 10.0), battery=5.0),
        }
        first = Task("t1", Vec3(100.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"t1": first}, speed_mps=10.0)
        sim.step(dt=1.0)
        held = drones["d1"].position
        self.assertGreater(held.x, 0.0)
        nxt = Task("t2", Vec3(held.x, 80.0, 10.0))
        sim.mesh.pending_mission = {("d1",): nxt}
        sim.step(dt=1.0)
        self.assertEqual(drones["d1"].active_task_id, "t2")
        self.assertEqual(nxt.assigned_to, "d1")
        self.assertIsNone(first.assigned_to)
        self.assertAlmostEqual(drones["d1"].position.x, held.x)
        self.assertGreater(drones["d1"].position.y, held.y)

    def test_wrapped_task_map_is_walked(self) -> None:
        """An order book stored in a one-item sequence must still walk."""
        for book in (
            lambda order: ({"go": order},),
            lambda order: [{"go": order}],
        ):
            drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            sim = SwarmSimulation(drones, book(order), speed_mps=10.0)
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 1.0)
            self.assertIsInstance(sim.tasks, dict)
            self.assertEqual(drones["d1"].position.x, 10.0)
            self.assertEqual(order.assigned_to, "d1")
            self.assertFalse(order.completed)

    def test_wrapped_drone_map_is_walked(self) -> None:
        """A drone map stored in a one-item sequence must still walk the order."""
        for book in (
            lambda drone: ({"d1": drone},),
            lambda drone: [{"d1": drone}],
        ):
            drone = DroneState("d1", Vec3(0.0, 0.0, 10.0))
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            sim = SwarmSimulation(book(drone), {"go": order}, speed_mps=10.0)
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 1.0)
            self.assertIsInstance(sim.drones, dict)
            self.assertEqual(drone.position.x, 10.0)
            self.assertEqual(order.assigned_to, "d1")
            self.assertFalse(order.completed)

    def test_wrapped_mesh_is_walked(self) -> None:
        """A mesh stored in a one-item sequence must still walk the order."""
        for book in (
            lambda mesh: (mesh,),
            lambda mesh: [mesh],
        ):
            drone = DroneState("d1", Vec3(0.0, 0.0, 10.0))
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            mesh = MeshNetwork(comm_range=100.0, packet_loss=0.0)
            sim = SwarmSimulation(
                {"d1": drone},
                {"go": order},
                mesh=book(mesh),
                speed_mps=10.0,
            )
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 1.0)
            self.assertIsInstance(sim.mesh, MeshNetwork)
            self.assertEqual(drone.position.x, 10.0)
            self.assertEqual(order.assigned_to, "d1")
            self.assertFalse(order.completed)

    def test_wrapped_coordinator_is_walked(self) -> None:
        """A coordinator stored in a one-item sequence must still walk the order."""
        for book in (
            lambda coord: (coord,),
            lambda coord: [coord],
        ):
            drone = DroneState("d1", Vec3(0.0, 0.0, 10.0))
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            coord = SwarmCoordinator(heartbeat_timeout=3.0)
            sim = SwarmSimulation(
                {"d1": drone},
                {"go": order},
                coordinator=book(coord),
                speed_mps=10.0,
            )
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 1.0)
            self.assertIsInstance(sim.coordinator, SwarmCoordinator)
            self.assertEqual(drone.position.x, 10.0)
            self.assertEqual(order.assigned_to, "d1")
            self.assertFalse(order.completed)

    def test_wrapped_geofence_is_not_flown_through(self) -> None:
        """A geofence stored in a one-item sequence must still hold the vehicle out."""
        for book in (
            lambda fence: (fence,),
            lambda fence: [fence],
        ):
            drone = DroneState("d1", Vec3(0.0, 0.0, 10.0))
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            cylinder = NoFlyCylinder(15.0, 0.0, radius=5.0, min_z=0.0, max_z=40.0)
            fence = GeofenceManager(zones=cylinder)
            sim = SwarmSimulation(
                {"d1": drone},
                {"go": order},
                geofence=book(fence),
                speed_mps=10.0,
            )
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 1.0)
            self.assertIsInstance(sim.geofence, GeofenceManager)
            self.assertGreater(drone.position.y, 0.0)
            self.assertLess(drone.position.x, 10.0)
            self.assertFalse(cylinder.contains(drone.position, 0.0))
            self.assertEqual(order.assigned_to, "d1")
            self.assertFalse(order.completed)

    def test_wrapped_bounds_object_holds_the_edge(self) -> None:
        """Operational bounds stored in a one-item sequence must hold the edge."""
        for book in (
            lambda bounds: (bounds,),
            lambda bounds: [bounds],
        ):
            drone = DroneState("d1", Vec3(15.0, 0.0, 10.0))
            order = Task("go", Vec3(80.0, 0.0, 10.0))
            bounds = GeofenceBounds(Vec3(0.0, 0.0, 0.0), Vec3(20.0, 40.0, 40.0))
            sim = SwarmSimulation(
                {"d1": drone},
                {"go": order},
                geofence=book(bounds),
                speed_mps=10.0,
            )
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 1.0)
            self.assertIsInstance(sim.geofence, GeofenceBounds)
            self.assertEqual(drone.position.x, 20.0)
            self.assertEqual(drone.position.y, 0.0)
            self.assertEqual(order.assigned_to, "d1")
            self.assertFalse(order.completed)

    def test_wrapped_pending_book_retargets(self) -> None:
        """A pending book stored in a one-item sequence must turn from the current position."""
        for book in (
            lambda nxt: ({"d1": nxt},),
            lambda nxt: [{"d1": nxt}],
        ):
            drones = {
                "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
                "d2": DroneState("d2", Vec3(10.0, 0.0, 10.0), battery=5.0),
            }
            first = Task("t1", Vec3(100.0, 0.0, 10.0))
            sim = SwarmSimulation(drones, {"t1": first}, speed_mps=10.0)
            sim.step(dt=1.0)
            held = drones["d1"].position
            self.assertGreater(held.x, 0.0)
            nxt = Task("t2", Vec3(held.x, 80.0, 10.0))
            sim.mesh.pending_mission = book(nxt)
            sim.step(dt=1.0)
            self.assertEqual(drones["d1"].active_task_id, "t2")
            self.assertEqual(nxt.assigned_to, "d1")
            self.assertIsNone(first.assigned_to)
            self.assertAlmostEqual(drones["d1"].position.x, held.x)
            self.assertGreater(drones["d1"].position.y, held.y)

    def test_wrapped_bounds_map_holds_the_edge(self) -> None:
        """A bounds map stored in a one-item sequence must hold the edge."""
        raw = {
            "min_x": 0.0,
            "min_y": 0.0,
            "min_z": 0.0,
            "max_x": 20.0,
            "max_y": 40.0,
            "max_z": 40.0,
        }
        for book in ((raw,), [raw]):
            drone = DroneState("d1", Vec3(15.0, 0.0, 10.0))
            order = Task("go", Vec3(80.0, 0.0, 10.0))
            sim = SwarmSimulation(
                {"d1": drone},
                {"go": order},
                geofence=book,
                speed_mps=10.0,
            )
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 1.0)
            self.assertEqual(drone.position.x, 20.0)
            self.assertEqual(drone.position.y, 0.0)
            self.assertEqual(order.assigned_to, "d1")
            self.assertFalse(order.completed)

    def test_wrapped_order_is_walked(self) -> None:
        """An order stored in a one-item sequence must still be walked."""
        for book in (
            lambda order: {"go": (order,)},
            lambda order: {"go": [order]},
        ):
            drone = DroneState("d1", Vec3(0.0, 0.0, 10.0))
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            sim = SwarmSimulation({"d1": drone}, book(order), speed_mps=10.0)
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 1.0)
            self.assertIsInstance(sim.tasks["go"], Task)
            self.assertEqual(drone.position.x, 10.0)
            self.assertEqual(order.assigned_to, "d1")
            self.assertFalse(order.completed)

    def test_wrapped_drone_is_walked(self) -> None:
        """A drone stored in a one-item sequence must still walk the order."""
        for book in (
            lambda drone: {"d1": (drone,)},
            lambda drone: {"d1": [drone]},
        ):
            drone = DroneState("d1", Vec3(0.0, 0.0, 10.0))
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            sim = SwarmSimulation(book(drone), {"go": order}, speed_mps=10.0)
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 1.0)
            self.assertIsInstance(sim.drones["d1"], DroneState)
            self.assertEqual(drone.position.x, 10.0)
            self.assertEqual(order.assigned_to, "d1")
            self.assertFalse(order.completed)

    def test_wrapped_pending_order_retargets(self) -> None:
        """A pending order stored in a one-item sequence must turn from the current position."""
        for wrap in (
            lambda order: (order,),
            lambda order: [order],
        ):
            drones = {
                "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
                "d2": DroneState("d2", Vec3(10.0, 0.0, 10.0), battery=5.0),
            }
            first = Task("t1", Vec3(100.0, 0.0, 10.0))
            sim = SwarmSimulation(drones, {"t1": first}, speed_mps=10.0)
            sim.step(dt=1.0)
            held = drones["d1"].position
            self.assertGreater(held.x, 0.0)
            nxt = Task("t2", Vec3(held.x, 80.0, 10.0))
            sim.mesh.pending_mission = {"d1": wrap(nxt)}
            sim.step(dt=1.0)
            self.assertEqual(drones["d1"].active_task_id, "t2")
            self.assertEqual(nxt.assigned_to, "d1")
            self.assertIsNone(first.assigned_to)
            self.assertAlmostEqual(drones["d1"].position.x, held.x)
            self.assertGreater(drones["d1"].position.y, held.y)

    def test_wrapped_jam_set_stops_the_walker(self) -> None:
        """A jam set stored in a one-item sequence must stop that drone."""
        for jammed in (({"d1"},), [{"d1"}], (frozenset({"d1"}),), [frozenset({"d1"})]):
            drones = {
                "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
                "d2": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
            }
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
            sim.step(dt=1.0)
            self.assertEqual(drones["d1"].position.x, 10.0)
            sim.mesh.jammed_nodes = jammed
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 2.0)
            self.assertEqual(sim.mesh.jammed_nodes, {"d1"})
            self.assertEqual(drones["d1"].position.x, 10.0)
            self.assertEqual(order.assigned_to, "d2")
            self.assertEqual(drones["d2"].position.x, 190.0)

    def test_wrapped_jam_name_stops_the_walker(self) -> None:
        """A jammed name stored in a one-item sequence must stop that drone."""
        for jammed in (
            {("d1",)},
            frozenset({("d1",)}),
            [("d1",)],
            (("d1",),),
            [["d1"]],
            (["d1"],),
        ):
            drones = {
                "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
                "d2": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
            }
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
            sim.step(dt=1.0)
            self.assertEqual(drones["d1"].position.x, 10.0)
            sim.mesh.jammed_nodes = jammed
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 2.0)
            self.assertEqual(sim.mesh.jammed_nodes, {"d1"})
            self.assertEqual(drones["d1"].position.x, 10.0)
            self.assertEqual(order.assigned_to, "d2")
            self.assertEqual(drones["d2"].position.x, 190.0)

    def test_wrapped_cylinder_field_is_not_flown_through(self) -> None:
        """A cylinder field stored in a one-item sequence must not be flown through."""
        cylinder = NoFlyCylinder(15.0, 0.0, radius=5.0, min_z=0.0, max_z=40.0)
        zones = (
            NoFlyCylinder(15.0, 0.0, radius=[5.0], min_z=0.0, max_z=40.0),
            NoFlyCylinder(15.0, 0.0, radius=(5.0,), min_z=0.0, max_z=40.0),
            NoFlyCylinder([15.0], 0.0, radius=5.0, min_z=0.0, max_z=40.0),
            NoFlyCylinder((15.0,), 0.0, radius=5.0, min_z=0.0, max_z=40.0),
        )
        for zone in zones:
            drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            sim = SwarmSimulation(
                drones,
                {"go": order},
                geofence=GeofenceManager(zones=zone, safety_margin=0.0),
                speed_mps=10.0,
            )
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 1.0)
            self.assertFalse(cylinder.contains(drones["d1"].position, 0.0))
            self.assertGreater(drones["d1"].position.y, 0.0)
            self.assertLess(drones["d1"].position.x, 10.0)
            self.assertEqual(order.assigned_to, "d1")

    def test_wrapped_box_corner_is_not_flown_through(self) -> None:
        """A box corner component stored in a one-item sequence must not be flown through."""
        clean = NoFlyBox(Vec3(10.0, -5.0, 0.0), Vec3(20.0, 5.0, 40.0))
        zones = (
            NoFlyBox(Vec3([10.0], -5.0, 0.0), Vec3(20.0, 5.0, 40.0)),
            NoFlyBox(Vec3((10.0,), -5.0, 0.0), Vec3(20.0, 5.0, 40.0)),
            NoFlyBox(Vec3(10.0, -5.0, 0.0), Vec3([20.0], 5.0, 40.0)),
            NoFlyBox(Vec3(10.0, -5.0, 0.0), Vec3((20.0,), 5.0, 40.0)),
        )
        for zone in zones:
            drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            sim = SwarmSimulation(
                drones,
                {"go": order},
                geofence=GeofenceManager(zones=zone, safety_margin=0.0),
                speed_mps=10.0,
            )
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 1.0)
            self.assertFalse(clean.contains(drones["d1"].position, 0.0))
            self.assertGreater(drones["d1"].position.y, 0.0)
            self.assertLess(drones["d1"].position.x, 10.0)
            self.assertEqual(order.assigned_to, "d1")

    def test_wrapped_bounds_corner_holds_the_edge(self) -> None:
        """A bounds corner component stored in a one-item sequence must hold the edge."""
        boxes = (
            GeofenceBounds(Vec3(0.0, -50.0, 0.0), Vec3([20.0], 50.0, 50.0)),
            GeofenceBounds(Vec3(0.0, -50.0, 0.0), Vec3((20.0,), 50.0, 50.0)),
            GeofenceBounds(Vec3([0.0], -50.0, 0.0), Vec3(20.0, 50.0, 50.0)),
            GeofenceBounds(Vec3((0.0,), -50.0, 0.0), Vec3(20.0, 50.0, 50.0)),
        )
        for bounds in boxes:
            drones = {"d1": DroneState("d1", Vec3(15.0, 0.0, 10.0))}
            order = Task("go", Vec3(80.0, 0.0, 10.0))
            sim = SwarmSimulation(
                drones,
                {"go": order},
                geofence=GeofenceManager(bounds=bounds, safety_margin=0.0),
                speed_mps=10.0,
            )
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 1.0)
            self.assertEqual(drones["d1"].position.x, 20.0)
            self.assertEqual(drones["d1"].position.y, 0.0)
            self.assertEqual(order.assigned_to, "d1")
            self.assertFalse(order.completed)

    def test_wrapped_corner_object_is_respected(self) -> None:
        """A corner object stored in a one-item sequence must still shape the walk."""
        lo, hi = Vec3(10.0, -5.0, 0.0), Vec3(20.0, 5.0, 40.0)
        clean = NoFlyBox(lo, hi)
        for zone in (NoFlyBox((lo,), hi), NoFlyBox([lo], hi), NoFlyBox(lo, (hi,)), NoFlyBox(lo, [hi])):
            drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            sim = SwarmSimulation(
                drones,
                {"go": order},
                geofence=GeofenceManager(zones=zone, safety_margin=0.0),
                speed_mps=10.0,
            )
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 1.0)
            self.assertFalse(clean.contains(drones["d1"].position, 0.0))
            self.assertGreater(drones["d1"].position.y, 0.0)
            self.assertLess(drones["d1"].position.x, 10.0)
        origin, edge = Vec3(0.0, -50.0, 0.0), Vec3(20.0, 50.0, 50.0)
        for bounds in (
            GeofenceBounds(origin, (edge,)),
            GeofenceBounds(origin, [edge]),
            GeofenceBounds((origin,), edge),
        ):
            drones = {"d1": DroneState("d1", Vec3(15.0, 0.0, 10.0))}
            order = Task("go", Vec3(80.0, 0.0, 10.0))
            sim = SwarmSimulation(
                drones,
                {"go": order},
                geofence=GeofenceManager(bounds=bounds, safety_margin=0.0),
                speed_mps=10.0,
            )
            sim.step(dt=1.0)
            self.assertEqual(drones["d1"].position.x, 20.0)
            self.assertEqual(drones["d1"].position.y, 0.0)

    def test_nested_cylinder_field_is_not_flown_through(self) -> None:
        """A cylinder field nested in one-item sequences must not be flown through."""
        cylinder = NoFlyCylinder(15.0, 0.0, radius=5.0, min_z=0.0, max_z=40.0)
        zones = (
            NoFlyCylinder(15.0, 0.0, radius=[[5.0]], min_z=0.0, max_z=40.0),
            NoFlyCylinder(15.0, 0.0, radius=((5.0,),), min_z=0.0, max_z=40.0),
            NoFlyCylinder([[15.0]], 0.0, radius=5.0, min_z=0.0, max_z=40.0),
            NoFlyCylinder(((15.0,),), 0.0, radius=5.0, min_z=0.0, max_z=40.0),
        )
        for zone in zones:
            drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            sim = SwarmSimulation(
                drones,
                {"go": order},
                geofence=GeofenceManager(zones=zone, safety_margin=0.0),
                speed_mps=10.0,
            )
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 1.0)
            self.assertFalse(cylinder.contains(drones["d1"].position, 0.0))
            self.assertGreater(drones["d1"].position.y, 0.0)
            self.assertLess(drones["d1"].position.x, 10.0)
            self.assertEqual(order.assigned_to, "d1")

    def test_nested_corner_object_is_respected(self) -> None:
        """A corner nested in one-item sequences must still shape the walk."""
        lo, hi = Vec3(10.0, -5.0, 0.0), Vec3(20.0, 5.0, 40.0)
        clean = NoFlyBox(lo, hi)
        for zone in (
            NoFlyBox(((lo,),), hi),
            NoFlyBox([[lo]], hi),
            NoFlyBox(lo, ((hi,),)),
            NoFlyBox(lo, [[hi]]),
        ):
            drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            sim = SwarmSimulation(
                drones,
                {"go": order},
                geofence=GeofenceManager(zones=zone, safety_margin=0.0),
                speed_mps=10.0,
            )
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 1.0)
            self.assertFalse(clean.contains(drones["d1"].position, 0.0))
            self.assertGreater(drones["d1"].position.y, 0.0)
            self.assertLess(drones["d1"].position.x, 10.0)
        origin, edge = Vec3(0.0, -50.0, 0.0), Vec3(20.0, 50.0, 50.0)
        for bounds in (
            GeofenceBounds(origin, ((edge,),)),
            GeofenceBounds(origin, [[edge]]),
            GeofenceBounds(((origin,),), edge),
        ):
            drones = {"d1": DroneState("d1", Vec3(15.0, 0.0, 10.0))}
            order = Task("go", Vec3(80.0, 0.0, 10.0))
            sim = SwarmSimulation(
                drones,
                {"go": order},
                geofence=GeofenceManager(bounds=bounds, safety_margin=0.0),
                speed_mps=10.0,
            )
            sim.step(dt=1.0)
            self.assertEqual(drones["d1"].position.x, 20.0)
            self.assertEqual(drones["d1"].position.y, 0.0)

    def test_nested_fence_is_respected(self) -> None:
        """A fence nested in one-item sequences must still shape the walk."""
        cylinder = NoFlyCylinder(15.0, 0.0, radius=5.0, min_z=0.0, max_z=40.0)
        for wrap in (
            lambda fence: ((fence,),),
            lambda fence: [[fence]],
        ):
            drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            fence = GeofenceManager(zones=(cylinder,), safety_margin=0.0)
            sim = SwarmSimulation(drones, {"go": order}, geofence=wrap(fence), speed_mps=10.0)
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 1.0)
            self.assertFalse(cylinder.contains(drones["d1"].position, 0.0))
            self.assertGreater(drones["d1"].position.y, 0.0)
            self.assertLess(drones["d1"].position.x, 10.0)
        edge = GeofenceBounds(Vec3(0.0, -50.0, 0.0), Vec3(20.0, 50.0, 50.0))
        for wrap in (
            lambda bounds: ((bounds,),),
            lambda bounds: [[bounds]],
        ):
            drones = {"d1": DroneState("d1", Vec3(15.0, 0.0, 10.0))}
            order = Task("go", Vec3(80.0, 0.0, 10.0))
            sim = SwarmSimulation(drones, {"go": order}, geofence=wrap(edge), speed_mps=10.0)
            sim.step(dt=1.0)
            self.assertEqual(drones["d1"].position.x, 20.0)
            self.assertEqual(drones["d1"].position.y, 0.0)

    def test_nested_pending_order_retargets(self) -> None:
        """A pending order nested in one-item sequences must turn from the current position."""
        for wrap in (
            lambda order: ((order,),),
            lambda order: [[order]],
        ):
            drones = {
                "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
                "d2": DroneState("d2", Vec3(10.0, 0.0, 10.0), battery=5.0),
            }
            first = Task("t1", Vec3(100.0, 0.0, 10.0))
            sim = SwarmSimulation(drones, {"t1": first}, speed_mps=10.0)
            sim.step(dt=1.0)
            held = drones["d1"].position
            self.assertGreater(held.x, 0.0)
            nxt = Task("t2", Vec3(held.x, 80.0, 10.0))
            sim.mesh.pending_mission = {"d1": wrap(nxt)}
            sim.step(dt=1.0)
            self.assertEqual(drones["d1"].active_task_id, "t2")
            self.assertEqual(nxt.assigned_to, "d1")
            self.assertIsNone(first.assigned_to)
            self.assertAlmostEqual(drones["d1"].position.x, held.x)
            self.assertGreater(drones["d1"].position.y, held.y)

    def test_nested_order_is_walked(self) -> None:
        """An order nested in one-item sequences must still be walked."""
        for book in (
            lambda order: {"go": ((order,),)},
            lambda order: {"go": [[order]]},
        ):
            drone = DroneState("d1", Vec3(0.0, 0.0, 10.0))
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            sim = SwarmSimulation({"d1": drone}, book(order), speed_mps=10.0)
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 1.0)
            self.assertIsInstance(sim.tasks["go"], Task)
            self.assertEqual(drone.position.x, 10.0)
            self.assertEqual(order.assigned_to, "d1")
            self.assertFalse(order.completed)

    def test_nested_drone_is_walked(self) -> None:
        """A drone nested in one-item sequences must still walk the order."""
        for book in (
            lambda drone: {"d1": ((drone,),)},
            lambda drone: {"d1": [[drone]]},
        ):
            drone = DroneState("d1", Vec3(0.0, 0.0, 10.0))
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            sim = SwarmSimulation(book(drone), {"go": order}, speed_mps=10.0)
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 1.0)
            self.assertIsInstance(sim.drones["d1"], DroneState)
            self.assertEqual(drone.position.x, 10.0)
            self.assertEqual(order.assigned_to, "d1")
            self.assertFalse(order.completed)

    def test_nested_point_is_walked(self) -> None:
        """A point nested in one-item sequences must still be walked."""
        for wrap in (
            lambda point: ((point,),),
            lambda point: [[point]],
        ):
            drone = DroneState("d1", wrap(Vec3(0.0, 0.0, 10.0)))
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            sim = SwarmSimulation({"d1": drone}, {"go": order}, speed_mps=10.0)
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 1.0)
            self.assertIsInstance(drone.position, Vec3)
            self.assertEqual(drone.position.x, 10.0)
            self.assertEqual(order.assigned_to, "d1")
            drone = DroneState("d1", Vec3(0.0, 0.0, 10.0))
            order = Task("go", wrap(Vec3(40.0, 0.0, 10.0)))
            sim = SwarmSimulation({"d1": drone}, {"go": order}, speed_mps=10.0)
            sim.step(dt=1.0)
            self.assertIsInstance(order.target, Vec3)
            self.assertEqual(drone.position.x, 10.0)
            self.assertEqual(order.assigned_to, "d1")

    def test_nested_mesh_is_walked(self) -> None:
        """A mesh nested in one-item sequences must still carry the walk."""
        for wrap in (
            lambda mesh: ((mesh,),),
            lambda mesh: [[mesh]],
        ):
            drone = DroneState("d1", Vec3(0.0, 0.0, 10.0))
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            mesh = MeshNetwork()
            sim = SwarmSimulation({"d1": drone}, {"go": order}, mesh=wrap(mesh), speed_mps=10.0)
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 1.0)
            self.assertIsInstance(sim.mesh, MeshNetwork)
            self.assertEqual(drone.position.x, 10.0)
            self.assertEqual(order.assigned_to, "d1")
            self.assertFalse(order.completed)

    def test_nested_coordinator_is_walked(self) -> None:
        """A coordinator nested in one-item sequences must still run the walk."""
        for wrap in (
            lambda coord: ((coord,),),
            lambda coord: [[coord]],
        ):
            drone = DroneState("d1", Vec3(0.0, 0.0, 10.0))
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            coord = SwarmCoordinator()
            sim = SwarmSimulation(
                {"d1": drone},
                {"go": order},
                coordinator=wrap(coord),
                speed_mps=10.0,
            )
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 1.0)
            self.assertIsInstance(sim.coordinator, SwarmCoordinator)
            self.assertEqual(drone.position.x, 10.0)
            self.assertEqual(order.assigned_to, "d1")
            self.assertFalse(order.completed)

    def test_nested_task_map_is_walked(self) -> None:
        """A task map nested in one-item sequences must still be walked."""
        for wrap in (
            lambda book: ((book,),),
            lambda book: [[book]],
        ):
            drone = DroneState("d1", Vec3(0.0, 0.0, 10.0))
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            sim = SwarmSimulation({"d1": drone}, wrap({"go": order}), speed_mps=10.0)
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 1.0)
            self.assertIsInstance(sim.tasks, dict)
            self.assertEqual(drone.position.x, 10.0)
            self.assertEqual(order.assigned_to, "d1")
            self.assertFalse(order.completed)

    def test_nested_drone_map_is_walked(self) -> None:
        """A drone map nested in one-item sequences must still be walked."""
        for wrap in (
            lambda book: ((book,),),
            lambda book: [[book]],
        ):
            drone = DroneState("d1", Vec3(0.0, 0.0, 10.0))
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            sim = SwarmSimulation(wrap({"d1": drone}), {"go": order}, speed_mps=10.0)
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 1.0)
            self.assertIsInstance(sim.drones, dict)
            self.assertEqual(drone.position.x, 10.0)
            self.assertEqual(order.assigned_to, "d1")
            self.assertFalse(order.completed)

    def test_nested_jam_name_stops_the_walker(self) -> None:
        """A jammed name nested in one-item sequences must stop that drone."""
        for jammed in (
            {(("d1",),)},
            frozenset({(("d1",),)}),
            [[("d1",)]],
            ((("d1",),),),
        ):
            drones = {
                "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
                "d2": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
            }
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
            sim.step(dt=1.0)
            self.assertEqual(drones["d1"].position.x, 10.0)
            sim.mesh.jammed_nodes = jammed
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 2.0)
            self.assertEqual(sim.mesh.jammed_nodes, {"d1"})
            self.assertEqual(drones["d1"].position.x, 10.0)
            self.assertEqual(order.assigned_to, "d2")
            self.assertEqual(drones["d2"].position.x, 190.0)

    def test_nested_pending_book_retargets(self) -> None:
        """A pending book nested in one-item sequences must turn from the current position."""
        for wrap in (
            lambda book: ((book,),),
            lambda book: [[book]],
        ):
            drones = {
                "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
                "d2": DroneState("d2", Vec3(10.0, 0.0, 10.0), battery=5.0),
            }
            first = Task("t1", Vec3(100.0, 0.0, 10.0))
            sim = SwarmSimulation(drones, {"t1": first}, speed_mps=10.0)
            sim.step(dt=1.0)
            held = drones["d1"].position
            self.assertGreater(held.x, 0.0)
            nxt = Task("t2", Vec3(held.x, 80.0, 10.0))
            sim.mesh.pending_mission = wrap({"d1": nxt})
            sim.step(dt=1.0)
            self.assertEqual(drones["d1"].active_task_id, "t2")
            self.assertEqual(nxt.assigned_to, "d1")
            self.assertIsNone(first.assigned_to)
            self.assertAlmostEqual(drones["d1"].position.x, held.x)
            self.assertGreater(drones["d1"].position.y, held.y)

    def test_nested_pending_address_retargets(self) -> None:
        """A pending address nested in one-item tuples must turn from the current position."""
        for key in ((("d1",),), ((("d1",),),)):
            drones = {
                "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
                "d2": DroneState("d2", Vec3(10.0, 0.0, 10.0), battery=5.0),
            }
            first = Task("t1", Vec3(100.0, 0.0, 10.0))
            sim = SwarmSimulation(drones, {"t1": first}, speed_mps=10.0)
            sim.step(dt=1.0)
            held = drones["d1"].position
            self.assertGreater(held.x, 0.0)
            nxt = Task("t2", Vec3(held.x, 80.0, 10.0))
            sim.mesh.pending_mission = {key: nxt}
            sim.step(dt=1.0)
            self.assertEqual(drones["d1"].active_task_id, "t2")
            self.assertEqual(nxt.assigned_to, "d1")
            self.assertIsNone(first.assigned_to)
            self.assertAlmostEqual(drones["d1"].position.x, held.x)
            self.assertGreater(drones["d1"].position.y, held.y)

    def test_nested_jam_set_stops_the_walker(self) -> None:
        """A jam set nested in one-item sequences must stop that drone."""
        for jammed in (
            (({"d1"},),),
            [[{"d1"}]],
            ((({"d1"},),),),
            ((frozenset({"d1"}),),),
        ):
            drones = {
                "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
                "d2": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
            }
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
            sim.step(dt=1.0)
            self.assertEqual(drones["d1"].position.x, 10.0)
            sim.mesh.jammed_nodes = jammed
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 2.0)
            self.assertEqual(sim.mesh.jammed_nodes, {"d1"})
            self.assertEqual(drones["d1"].position.x, 10.0)
            self.assertEqual(order.assigned_to, "d2")
            self.assertEqual(drones["d2"].position.x, 190.0)

    def test_nested_cylinder_center_is_not_flown_through(self) -> None:
        """A cylinder center nested in one-item sequences must not be flown through."""
        cylinder = NoFlyCylinder(15.0, 0.0, radius=5.0, min_z=0.0, max_z=40.0)
        centers = (
            ((Vec3(15.0, 0.0, 0.0),),),
            [[Vec3(15.0, 0.0, 0.0)]],
        )
        for center in centers:
            drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            zones = {"center": center, "radius": 5.0, "min_z": 0.0, "max_z": 40.0}
            sim = SwarmSimulation(
                drones,
                {"go": order},
                geofence=GeofenceManager(zones=zones, safety_margin=0.0),
                speed_mps=10.0,
            )
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 1.0)
            self.assertFalse(cylinder.contains(drones["d1"].position, 0.0))
            self.assertGreater(drones["d1"].position.y, 0.0)
            self.assertLess(drones["d1"].position.x, 10.0)
            self.assertEqual(order.assigned_to, "d1")

    def test_nested_corner_point_is_not_flown_through(self) -> None:
        """A box corner nested in one-item sequences must not be flown through."""
        lo, hi = Vec3(10.0, -5.0, 0.0), Vec3(20.0, 5.0, 40.0)
        clean = NoFlyBox(lo, hi)
        zones = (
            {"min_corner": ((lo,),), "max_corner": hi},
            {"min_corner": lo, "max_corner": ((hi,),)},
            {"min_corner": [[lo]], "max_corner": [[hi]]},
        )
        for zone in zones:
            drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            sim = SwarmSimulation(
                drones,
                {"go": order},
                geofence=GeofenceManager(zones=zone, safety_margin=0.0),
                speed_mps=10.0,
            )
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 1.0)
            self.assertFalse(clean.contains(drones["d1"].position, 0.0))
            self.assertGreater(drones["d1"].position.y, 0.0)
            self.assertLess(drones["d1"].position.x, 10.0)
            self.assertEqual(order.assigned_to, "d1")

    def test_nested_zone_value_is_not_flown_through(self) -> None:
        """A zone nested in one-item sequences must not be flown through."""
        cylinder = NoFlyCylinder(15.0, 0.0, radius=5.0, min_z=0.0, max_z=40.0)
        for zones in ({"z": ((cylinder,),)}, {"z": [[cylinder]]}):
            drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
            order = Task("go", Vec3(40.0, 0.0, 10.0))
            sim = SwarmSimulation(
                drones,
                {"go": order},
                geofence=GeofenceManager(zones=zones, safety_margin=0.0),
                speed_mps=10.0,
            )
            sim.step(dt=1.0)
            self.assertEqual(sim.sim_time, 1.0)
            self.assertFalse(cylinder.contains(drones["d1"].position, 0.0))
            self.assertGreater(drones["d1"].position.y, 0.0)
            self.assertLess(drones["d1"].position.x, 10.0)
            self.assertEqual(order.assigned_to, "d1")

    def test_zone_set_value_is_not_flown_through(self) -> None:
        """A zone set nested in a map must not be flown through."""
        cylinder = NoFlyCylinder(15.0, 0.0, radius=5.0, min_z=0.0, max_z=40.0)
        drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(
            drones,
            {"go": order},
            geofence=GeofenceManager(zones={"z": {((cylinder,),)}}, safety_margin=0.0),
            speed_mps=10.0,
        )
        sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 1.0)
        self.assertFalse(cylinder.contains(drones["d1"].position, 0.0))
        self.assertGreater(drones["d1"].position.y, 0.0)
        self.assertLess(drones["d1"].position.x, 10.0)
        self.assertEqual(order.assigned_to, "d1")

    def test_jam_dict_stops_the_walker(self) -> None:
        """A jam map of names must stop that drone."""
        drones = {
            "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
            "d2": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
        }
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
        sim.step(dt=1.0)
        self.assertEqual(drones["d1"].position.x, 10.0)
        sim.mesh.jammed_nodes = {"d1": True}
        sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 2.0)
        self.assertEqual(sim.mesh.jammed_nodes, {"d1"})
        self.assertEqual(drones["d1"].position.x, 10.0)
        self.assertEqual(order.assigned_to, "d2")
        self.assertEqual(drones["d2"].position.x, 190.0)

    def test_zone_radius_set_is_not_flown_through(self) -> None:
        """A radius stored as a one-item set must not be flown through."""
        cylinder = NoFlyCylinder(15.0, 0.0, radius=frozenset({5.0}), min_z=0.0, max_z=40.0)
        drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(
            drones,
            {"go": order},
            geofence=GeofenceManager(zones=cylinder, safety_margin=0.0),
            speed_mps=10.0,
        )
        sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 1.0)
        self.assertFalse(cylinder.contains(drones["d1"].position, 0.0))
        self.assertGreater(drones["d1"].position.y, 0.0)
        self.assertLess(drones["d1"].position.x, 10.0)
        self.assertEqual(order.assigned_to, "d1")

    def test_position_set_still_walks(self) -> None:
        """A position stored as a one-item set must still walk."""
        drone = DroneState("d1", Vec3(0.0, 0.0, 10.0))
        drone.position = frozenset({Vec3(0.0, 0.0, 10.0)})
        drones = {"d1": drone}
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
        sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 1.0)
        self.assertEqual(drones["d1"].position.x, 10.0)
        self.assertEqual(order.assigned_to, "d1")

    def test_box_corner_set_is_not_flown_through(self) -> None:
        """A box corner stored as a one-item set must not be flown through."""
        box = NoFlyBox(frozenset({Vec3(10.0, -5.0, 0.0)}), Vec3(20.0, 5.0, 40.0))
        drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(
            drones,
            {"go": order},
            geofence=GeofenceManager(zones=box, safety_margin=0.0),
            speed_mps=10.0,
        )
        sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 1.0)
        self.assertGreater(drones["d1"].position.y, 0.0)
        self.assertLess(drones["d1"].position.x, 10.0)
        self.assertEqual(order.assigned_to, "d1")

    def test_zone_center_set_is_not_flown_through(self) -> None:
        """A cylinder center stored as a one-item set must not be flown through."""
        drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(
            drones,
            {"go": order},
            geofence=GeofenceManager(
                zones={
                    "z": {
                        "center": frozenset({Vec3(15.0, 0.0, 0.0)}),
                        "radius": 5.0,
                        "min_z": 0.0,
                        "max_z": 40.0,
                    }
                },
                safety_margin=0.0,
            ),
            speed_mps=10.0,
        )
        sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 1.0)
        self.assertGreater(drones["d1"].position.y, 0.0)
        self.assertLess(drones["d1"].position.x, 10.0)
        self.assertEqual(order.assigned_to, "d1")

    def test_dict_corner_set_is_not_flown_through(self) -> None:
        """A mapped corner stored as a one-item set must not be flown through."""
        drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(
            drones,
            {"go": order},
            geofence=GeofenceManager(
                zones={
                    "z": {
                        "min_corner": frozenset({Vec3(10.0, -5.0, 0.0)}),
                        "max_corner": Vec3(20.0, 5.0, 40.0),
                    }
                },
                safety_margin=0.0,
            ),
            speed_mps=10.0,
        )
        sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 1.0)
        self.assertGreater(drones["d1"].position.y, 0.0)
        self.assertLess(drones["d1"].position.x, 10.0)
        self.assertEqual(order.assigned_to, "d1")

    def test_center_field_set_is_not_flown_through(self) -> None:
        """A center field stored as a one-item set must not be flown through."""
        drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(
            drones,
            {"go": order},
            geofence=GeofenceManager(
                zones={
                    "z": {
                        "center_x": frozenset({15.0}),
                        "center_y": 0.0,
                        "radius": 5.0,
                        "min_z": 0.0,
                        "max_z": 40.0,
                    }
                },
                safety_margin=0.0,
            ),
            speed_mps=10.0,
        )
        sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 1.0)
        self.assertGreater(drones["d1"].position.y, 0.0)
        self.assertLess(drones["d1"].position.x, 10.0)
        self.assertEqual(order.assigned_to, "d1")

    def test_fence_set_is_not_flown_through(self) -> None:
        """A fence stored as a one-item set must not be flown through."""
        cylinder = NoFlyCylinder(15.0, 0.0, radius=5.0, min_z=0.0, max_z=40.0)
        drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(
            drones,
            {"go": order},
            geofence=frozenset({GeofenceManager(zones=cylinder, safety_margin=0.0)}),
            speed_mps=10.0,
        )
        sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 1.0)
        self.assertGreater(drones["d1"].position.y, 0.0)
        self.assertLess(drones["d1"].position.x, 10.0)
        self.assertEqual(order.assigned_to, "d1")

    def test_coordinator_set_still_walks(self) -> None:
        """A coordinator stored as a one-item set must still walk."""
        drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(
            drones,
            {"go": order},
            coordinator=frozenset({SwarmCoordinator()}),
            speed_mps=10.0,
        )
        sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 1.0)
        self.assertEqual(drones["d1"].position.x, 10.0)
        self.assertEqual(order.assigned_to, "d1")

    def test_mesh_set_still_walks(self) -> None:
        """A mesh stored as a one-item set must still walk."""
        drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))}
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(
            drones,
            {"go": order},
            mesh=frozenset({MeshNetwork()}),
            speed_mps=10.0,
        )
        sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 1.0)
        self.assertEqual(drones["d1"].position.x, 10.0)
        self.assertEqual(order.assigned_to, "d1")

    def test_jam_name_set_stops_the_walker(self) -> None:
        """A jam name stored as a one-item set must stop that drone."""
        drones = {
            "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
            "d2": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
        }
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
        sim.step(dt=1.0)
        self.assertEqual(drones["d1"].position.x, 10.0)
        sim.mesh.jammed_nodes = {frozenset({"d1"})}
        sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 2.0)
        self.assertEqual(sim.mesh.jammed_nodes, {"d1"})
        self.assertEqual(drones["d1"].position.x, 10.0)
        self.assertEqual(order.assigned_to, "d2")
        self.assertEqual(drones["d2"].position.x, 190.0)

    def test_jam_dict_key_set_stops_the_walker(self) -> None:
        """A jam map key stored as a one-item set must stop that drone."""
        drones = {
            "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
            "d2": DroneState("d2", Vec3(200.0, 0.0, 10.0)),
        }
        order = Task("go", Vec3(40.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"go": order}, speed_mps=10.0)
        sim.step(dt=1.0)
        self.assertEqual(drones["d1"].position.x, 10.0)
        sim.mesh.jammed_nodes = {frozenset({"d1"}): True}
        sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 2.0)
        self.assertEqual(sim.mesh.jammed_nodes, {"d1"})
        self.assertEqual(drones["d1"].position.x, 10.0)
        self.assertEqual(order.assigned_to, "d2")
        self.assertEqual(drones["d2"].position.x, 190.0)

    def test_pending_address_set_retargets(self) -> None:
        """A pending address stored as a one-item set must turn from here."""
        drones = {
            "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
            "d2": DroneState("d2", Vec3(10.0, 0.0, 10.0), battery=5.0),
        }
        first = Task("t1", Vec3(100.0, 0.0, 10.0))
        sim = SwarmSimulation(drones, {"t1": first}, speed_mps=10.0)
        sim.step(dt=1.0)
        held = drones["d1"].position
        self.assertGreater(held.x, 0.0)
        nxt = Task("t2", Vec3(held.x, 80.0, 10.0))
        sim.mesh.pending_mission = {frozenset({"d1"}): nxt}
        sim.step(dt=1.0)
        self.assertEqual(sim.sim_time, 2.0)
        self.assertEqual(drones["d1"].active_task_id, "t2")
        self.assertEqual(nxt.assigned_to, "d1")
        self.assertIsNone(first.assigned_to)
        self.assertAlmostEqual(drones["d1"].position.x, held.x)
        self.assertGreater(drones["d1"].position.y, held.y)

    def test_invalid_duration_keeps_the_clock(self) -> None:
        sim = SwarmSimulation(drones={}, tasks={})
        for dt in (-1.0, float("nan"), float("inf"), float("-inf"), None):
            with self.assertRaises(ValueError):
                sim.step(dt=dt)
            self.assertEqual(sim.sim_time, 0.0)
        sim.sim_time = 1e308
        with self.assertRaises(ValueError):
            sim.step(dt=1e308)
        self.assertEqual(sim.sim_time, 1e308)
        sim.sim_time = 0.0
        sim.step(dt=1.5)
        self.assertEqual(sim.sim_time, 1.5)
        json.dumps({"sim_time": sim.sim_time}, allow_nan=False)


def test_non_finite_heartbeat_timeout_is_rejected() -> None:
    """A NaN timeout is refused on reclaim; one second still reclaims a stale task."""
    coord = SwarmCoordinator(float("nan"))
    drone = DroneState("a", Vec3(0, 0, 0), last_heartbeat=0.0, active_task_id="t")
    task = Task("t", Vec3(1, 0, 0), assigned_to="a")
    with pytest.raises(ValueError):
        coord.reclaim_stale_tasks({"a": drone}, {"t": task}, 10.0)
    drone = DroneState("a", Vec3(0, 0, 0), last_heartbeat=0.0, active_task_id="t")
    task = Task("t", Vec3(1, 0, 0), assigned_to="a")
    reclaimed = SwarmCoordinator(1.0).reclaim_stale_tasks({"a": drone}, {"t": task}, 10.0)
    assert reclaimed == 1
    assert task.assigned_to is None


if __name__ == "__main__":
    unittest.main()
