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
