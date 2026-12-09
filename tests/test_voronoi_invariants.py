"""Deterministic invariant and boundary tests for VoronoiCoverage."""
from __future__ import annotations

import math

import pytest

from swarm_net.voronoi_cov import VoronoiCoverage


def test_lloyd_step_decreases_or_preserves_coverage_cost() -> None:
    cov = VoronoiCoverage(width=10.0, height=10.0, resolution=20)
    positions = [(1.0, 1.0), (2.0, 2.0), (8.5, 9.0)]
    prev_cost = cov.coverage_cost(positions)
    for _ in range(10):
        positions = cov.step(positions, gain=0.5)
        cost = cov.coverage_cost(positions)
        assert cost <= prev_cost + 1e-12
        prev_cost = cost


def test_sites_remain_inside_bounding_box() -> None:
    cov = VoronoiCoverage(width=10.0, height=8.0, resolution=16)
    positions = [(0.0, 0.0), (10.0, 8.0), (5.0, 4.0)]
    for _ in range(10):
        positions = cov.step(positions, gain=1.0)
        for x, y in positions:
            assert 0.0 <= x <= cov.width
            assert 0.0 <= y <= cov.height


def test_symmetric_initial_sites_remain_symmetric() -> None:
    cov = VoronoiCoverage(width=10.0, height=10.0, resolution=20)
    positions = [(2.0, 2.0), (8.0, 2.0), (2.0, 8.0), (8.0, 8.0)]
    for _ in range(5):
        positions = cov.step(positions, gain=0.5)
        (x0, y0), (x1, y1), (x2, y2), (x3, y3) = positions
        assert math.isclose(x0 + x1, cov.width, rel_tol=1e-9, abs_tol=1e-9)
        assert math.isclose(y0, y1, rel_tol=1e-9, abs_tol=1e-9)
        assert math.isclose(x2 + x3, cov.width, rel_tol=1e-9, abs_tol=1e-9)
        assert math.isclose(y2, y3, rel_tol=1e-9, abs_tol=1e-9)
        assert math.isclose(y0 + y2, cov.height, rel_tol=1e-9, abs_tol=1e-9)
        assert math.isclose(x0, x2, rel_tol=1e-9, abs_tol=1e-9)


def test_empty_and_duplicate_sites_guards() -> None:
    cov = VoronoiCoverage(width=10.0, height=10.0, resolution=10)
    assert cov.centroids([]) == []
    assert cov.step([]) == []
    assert math.isinf(cov.coverage_cost([]))

    dup = [(5.0, 5.0), (5.0, 5.0)]
    stepped = cov.step(dup, gain=0.5)
    assert len(stepped) == 2
    assert all(0.0 <= x <= cov.width and 0.0 <= y <= cov.height for x, y in stepped)
    assert math.isfinite(cov.coverage_cost(stepped))


@pytest.mark.parametrize("bad", [(math.nan, 1.0), (1.0, math.inf), (-math.inf, 0.0)])
def test_non_finite_coordinates_and_invalid_params(bad: tuple[float, float]) -> None:
    assert math.isinf(VoronoiCoverage._sq_dist((1.0, 1.0), bad))
    with pytest.raises(ValueError):
        VoronoiCoverage(width=0.0, height=10.0)
    with pytest.raises(ValueError):
        VoronoiCoverage(width=10.0, height=10.0, resolution=1)
    cov = VoronoiCoverage(width=10.0, height=10.0)
    with pytest.raises(ValueError):
        cov.step([(1.0, 1.0)], gain=0.0)
    with pytest.raises(ValueError):
        cov.step([(1.0, 1.0)], gain=1.5)


