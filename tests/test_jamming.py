"""Unit tests for jam-zone attenuation, packet loss, and auction re-bids."""

import unittest

from swarm_net.coordinator import SwarmCoordinator
from swarm_net.jamming import JamZone, JammingSimulator
from swarm_net.models import DroneState, Task, Vec3


class TestJammingAndRebid(unittest.TestCase):
    """Verify RF jamming loss and consensus auction re-bid recovery."""

    def test_jam_zone_attenuation_and_packet_drop(self) -> None:
        zone = JamZone(zone_id="jz-1", center=Vec3(10.0, 0.0, 0.0), radius=10.0, peak_loss=0.8)
        self.assertAlmostEqual(zone.attenuation_at(Vec3(10.0, 0.0, 0.0)), 0.8)
        self.assertAlmostEqual(zone.attenuation_at(Vec3(15.0, 0.0, 0.0)), 0.4)
        self.assertEqual(zone.attenuation_at(Vec3(20.0, 0.0, 0.0)), 0.0)

        sim = JammingSimulator(zones=[zone], seed=7)
        drops = sum(
            1 for _ in range(200) if sim.should_drop(Vec3(10.0, 0.0, 0.0), Vec3(0.0, 0.0, 0.0))
        )
        self.assertGreater(drops, 120)
        self.assertLess(drops, 190)

    def test_consensus_auction_rebid_under_jamming(self) -> None:
        zone = JamZone(zone_id="jz-core", center=Vec3(0.0, 0.0, 0.0), radius=5.0, peak_loss=1.0)
        sim = JammingSimulator(zones=[zone], seed=1)
        coord = SwarmCoordinator(heartbeat_timeout=2.0)

        drones = {
            "uav-1": DroneState("uav-1", Vec3(1.0, 0.0, 0.0), battery=95.0, last_heartbeat=0.0),
            "uav-2": DroneState("uav-2", Vec3(20.0, 0.0, 0.0), battery=90.0, last_heartbeat=3.0),
        }
        tasks = {"t-1": Task("t-1", Vec3(10.0, 0.0, 0.0), priority=2)}

        self.assertEqual(coord.allocate_tasks(drones, tasks), 1)
        self.assertEqual(tasks["t-1"].assigned_to, "uav-1")

        # uav-1 enters jam zone so its heartbeat packet drops at t=3.0
        self.assertTrue(sim.should_drop(drones["uav-1"].position, Vec3(20.0, 0.0, 0.0)))
        reclaimed = coord.reclaim_stale_tasks(drones, tasks, now=3.0)
        self.assertEqual(reclaimed, 1)

        drones["uav-1"].alive = False
        self.assertEqual(coord.allocate_tasks(drones, tasks), 1)
        self.assertEqual(tasks["t-1"].assigned_to, "uav-2")

    def test_jam_zone_attenuation_guards_non_finite_inputs(self) -> None:
        nan = float("nan")
        point = Vec3(0.0, 0.0, 0.0)
        with self.assertRaises(ValueError):
            JamZone("jz-nan-r", Vec3(0.0, 0.0, 0.0), radius=nan).attenuation_at(point)
        with self.assertRaises(ValueError):
            JamZone("jz-nan-p", Vec3(0.0, 0.0, 0.0), radius=10.0, peak_loss=nan).attenuation_at(point)
        with self.assertRaises(ValueError):
            JamZone("jz-nan-d", Vec3(0.0, 0.0, 0.0), radius=10.0).attenuation_at(Vec3(nan, 0.0, 0.0))

    def test_non_finite_sample_point_raises(self) -> None:
        zone = JamZone("z", Vec3(0.0, 0.0, 0.0), radius=10.0, peak_loss=1.0)
        self.assertEqual(zone.attenuation_at(Vec3(0.0, 0.0, 0.0)), 1.0)
        self.assertEqual(zone.attenuation_at(Vec3(10.0, 0.0, 0.0)), 0.0)
        with self.assertRaises(ValueError):
            zone.attenuation_at(Vec3(float("nan"), 0.0, 0.0))

    def test_non_finite_jam_zone_raises(self) -> None:
        point = Vec3(0.0, 0.0, 0.0)
        finite = JamZone("z", Vec3(0.0, 0.0, 0.0), radius=10.0, peak_loss=1.0)
        self.assertEqual(finite.attenuation_at(point), 1.0)
        zero_radius = JamZone("z", Vec3(0.0, 0.0, 0.0), radius=0.0, peak_loss=1.0)
        self.assertEqual(zero_radius.attenuation_at(point), 0.0)
        with self.assertRaises(ValueError):
            JamZone("z", Vec3(float("nan"), 0.0, 0.0), radius=10.0, peak_loss=1.0).attenuation_at(point)


if __name__ == "__main__":
    unittest.main()
