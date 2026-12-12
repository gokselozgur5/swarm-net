"""Unit tests for dynamic formation generators."""

import math
import unittest

import pytest

from swarm_net.formation import (
    generate_formation,
    grid_formation,
    line_formation,
    ring_formation,
    vee_formation,
)
from swarm_net.models import Vec3


class TestFormation(unittest.TestCase):
    """Verify line, vee, grid, ring topologies and validation."""

    def setUp(self) -> None:
        self.origin = Vec3(0.0, 0.0, 10.0)

    def test_line_formation_spacing_and_heading(self) -> None:
        pts = generate_formation("line", self.origin, 3, spacing=4.0, heading=0.0)
        self.assertEqual(len(pts), 3)
        self.assertAlmostEqual(pts[0].distance_to(pts[1]), 4.0)
        self.assertAlmostEqual(pts[1].x, 0.0)

    def test_vee_formation_symmetry(self) -> None:
        pts = generate_formation("vee", self.origin, 3, spacing=5.0, heading=0.0)
        self.assertEqual(pts[0], self.origin)
        self.assertAlmostEqual(pts[1].x, pts[2].x)
        self.assertAlmostEqual(pts[1].y, -pts[2].y)

    def test_vee_formation_side_convention_parity(self) -> None:
        zero = Vec3(0.0, 0.0, 0.0)
        self.assertEqual(
            generate_formation("vee", zero, 2, spacing=2.0, heading=0.0),
            [Vec3(0.0, 0.0, 0.0), Vec3(-2.0, 2.0, 0.0)],
        )
        self.assertEqual(
            generate_formation("vee", zero, 3, spacing=2.0, heading=0.0),
            [Vec3(0.0, 0.0, 0.0), Vec3(-2.0, 2.0, 0.0), Vec3(-2.0, -2.0, 0.0)],
        )
        self.assertEqual(
            generate_formation("vee", zero, 4, spacing=2.0, heading=0.0),
            [
                Vec3(0.0, 0.0, 0.0),
                Vec3(-2.0, 2.0, 0.0),
                Vec3(-2.0, -2.0, 0.0),
                Vec3(-4.0, 4.0, 0.0),
            ],
        )

    def test_grid_and_ring_formations(self) -> None:
        grid = generate_formation("grid", self.origin, 4, spacing=6.0)
        self.assertEqual(len(grid), 4)
        self.assertAlmostEqual(grid[0].distance_to(grid[1]), 6.0)

        ring = generate_formation("ring", self.origin, 6, spacing=5.0)
        self.assertEqual(len(ring), 6)
        self.assertAlmostEqual(ring[0].distance_to(ring[1]), 5.0)

    def test_edge_cases_and_validation(self) -> None:
        self.assertEqual(generate_formation("ring", self.origin, 0), [])
        self.assertEqual(generate_formation("ring", self.origin, 1), [self.origin])
        with self.assertRaises(ValueError):
            generate_formation("unknown", self.origin, 3)
        with self.assertRaises(ValueError):
            generate_formation("line", self.origin, -1)
        with self.assertRaises(ValueError):
            generate_formation("line", self.origin, 2, spacing=0.0)

    def test_rejects_non_finite_spacing_and_heading(self) -> None:
        for bad in (float("nan"), float("inf"), float("-inf")):
            with self.assertRaises(ValueError):
                generate_formation("line", self.origin, 2, spacing=bad)
            with self.assertRaises(ValueError):
                generate_formation("ring", self.origin, 2, heading=bad)


def test_vee_formation_rejects_non_finite_center() -> None:
    """A NaN center component must not be copied into the vee."""
    finite = vee_formation(Vec3(0.0, 0.0, 0.0), 3, 5.0, 0.0)
    assert finite == [
        Vec3(0.0, 0.0, 0.0),
        Vec3(-5.0, 5.0, 0.0),
        Vec3(-5.0, -5.0, 0.0),
    ]
    with pytest.raises(ValueError):
        vee_formation(Vec3(float("nan"), 0.0, 0.0), 3, 5.0, 0.0)


def test_grid_formation_rejects_non_finite_center() -> None:
    """A NaN center component must not be copied into the grid."""
    finite = grid_formation(Vec3(0.0, 0.0, 0.0), 1, 5.0, 0.0)
    assert finite == [Vec3(0.0, 0.0, 0.0)]
    with pytest.raises(ValueError):
        grid_formation(Vec3(float("nan"), 0.0, 0.0), 1, 5.0, 0.0)


def test_ring_formation_rejects_non_finite_center() -> None:
    """A NaN center component must not be copied into the ring."""
    finite = ring_formation(Vec3(0.0, 0.0, 0.0), 4, 5.0, 0.0)
    assert finite == [
        Vec3(3.5355339059327378, 0.0, 0.0),
        Vec3(2.1648901405887333e-16, 3.5355339059327378, 0.0),
        Vec3(-3.5355339059327378, 4.3297802811774667e-16, 0.0),
        Vec3(-6.4946704217662e-16, -3.5355339059327378, 0.0),
    ]
    with pytest.raises(ValueError):
        ring_formation(Vec3(float("nan"), 0.0, 0.0), 4, 5.0, 0.0)


def test_line_formation_rejects_non_finite_center() -> None:
    """A NaN center component must not be copied into the line."""
    finite = line_formation(Vec3(0.0, 0.0, 0.0), 2, 5.0, 0.0)
    assert finite[0].x == -2.5
    assert finite[1].x == 2.5
    with pytest.raises(ValueError):
        line_formation(Vec3(float("nan"), 0.0, 0.0), 2, 5.0, 0.0)


if __name__ == "__main__":
    unittest.main()
