"""Deterministic invariant and boundary tests for 2D SLAM."""

from __future__ import annotations

import math

from swarm_net.slam_2d import OccupancyGrid2D, Slam2D


def test_empty_scan_is_noop() -> None:
    """Empty scan leaves all grid cells at zero log-odds."""
    grid = OccupancyGrid2D(width=10, height=10, resolution=1.0)
    slam = Slam2D(grid=grid, max_range=5.0)
    slam.update_scan((2.0, 2.0, 0.0), [])
    assert all(cell == 0.0 for row in grid.grid for cell in row)
    assert slam.occupied_cells() == []


def test_occupied_cell_log_odds_monotonicity() -> None:
    """Repeated hits monotonically increase log-odds up to l_max."""
    grid = OccupancyGrid2D(width=10, height=10, resolution=1.0)
    slam = Slam2D(grid=grid, max_range=8.0)
    prev = grid.grid[2][5]
    for _ in range(10):
        slam.update_scan((2.0, 2.0, 0.0), [(0.0, 3.0)])
        curr = grid.grid[2][5]
        assert curr >= prev
        assert curr <= grid.l_max
        prev = curr
    assert grid.grid[2][5] == grid.l_max
    assert (5, 2) in slam.occupied_cells()
