"""Unit tests for 3D pairwise ORCA velocity clamping."""

import math
import unittest

from swarm_net.models import Vec3
from swarm_net.orca import OrcaConfig, clamp_velocity_3d, resolve_swarm_velocities


class TestOrca(unittest.TestCase):
    def test_speed_limit_enforced(self) -> None:
        cfg = OrcaConfig(max_speed=5.0)
        v = clamp_velocity_3d(
            Vec3(0.0, 0.0, 0.0),
            Vec3(0.0, 0.0, 0.0),
            Vec3(10.0, 0.0, 0.0),
            [],
            cfg,
        )
        self.assertAlmostEqual(math.sqrt(v.x**2 + v.y**2 + v.z**2), 5.0, places=5)

    def test_overlap_pushes_apart(self) -> None:
        cfg = OrcaConfig(agent_radius=2.0, max_speed=10.0)
        v = clamp_velocity_3d(
            Vec3(0.0, 0.0, 0.0),
            Vec3(1.0, 0.0, 0.0),
            Vec3(1.0, 0.0, 0.0),
            [(Vec3(1.0, 0.0, 0.0), Vec3(-1.0, 0.0, 0.0))],
            cfg,
        )
        self.assertLess(v.x, 0.0)

    def test_3d_vertical_avoidance(self) -> None:
        cfg = OrcaConfig(agent_radius=2.0, max_speed=10.0)
        v = clamp_velocity_3d(
            Vec3(0.0, 0.0, 0.0),
            Vec3(0.0, 0.0, 1.0),
            Vec3(0.0, 0.0, 1.0),
            [(Vec3(0.0, 0.0, 1.0), Vec3(0.0, 0.0, -1.0))],
            cfg,
        )
        self.assertLess(v.z, 0.0)

    def test_resolve_swarm_velocities_keys(self) -> None:
        positions = {"d1": Vec3(0.0, 0.0, 0.0), "d2": Vec3(1.5, 0.0, 0.0)}
        velocities = {"d1": Vec3(2.0, 0.0, 0.0), "d2": Vec3(-2.0, 0.0, 0.0)}
        preferred = {"d1": Vec3(2.0, 0.0, 0.0), "d2": Vec3(-2.0, 0.0, 0.0)}
        resolved = resolve_swarm_velocities(positions, velocities, preferred)
        self.assertEqual(set(resolved.keys()), {"d1", "d2"})
        self.assertLess(resolved["d1"].x, preferred["d1"].x)
        self.assertGreater(resolved["d2"].x, preferred["d2"].x)


if __name__ == "__main__":
    unittest.main()
