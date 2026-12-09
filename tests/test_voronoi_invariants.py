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
