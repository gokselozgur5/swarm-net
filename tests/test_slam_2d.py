"""Tests for 2D occupancy grid and log-odds ray-cast SLAM."""

from swarm_net.slam_2d import OccupancyGrid2D, Slam2D, bresenham_ray


def test_bresenham_ray_endpoints():
    ray = bresenham_ray(0, 0, 3, 2)
    assert ray[0] == (0, 0)
    assert ray[-1] == (3, 2)
    assert len(ray) == 4


def test_occupancy_grid_log_odds_clamping():
    grid = OccupancyGrid2D(width=10, height=10, resolution=0.5, l_min=-2.0, l_max=2.0)
    for _ in range(10):
        grid.update_cell(2, 2, 1.0)
    assert grid.grid[2][2] == 2.0
    assert grid.probability(2, 2) > 0.85


def test_slam_2d_marks_free_and_occupied():
    grid = OccupancyGrid2D(width=20, height=20, resolution=0.5)
    slam = Slam2D(grid=grid, max_range=8.0)
    for _ in range(3):
        slam.update_scan((1.0, 1.0, 0.0), [(0.0, 3.0)])
    # Origin (2, 2) and intermediate cells should be free; endpoint (8, 2) occupied.
    assert grid.probability(2, 2) < 0.5
    assert grid.probability(5, 2) < 0.5
    assert grid.probability(8, 2) >= 0.7
    assert (8, 2) in slam.occupied_cells(threshold=0.7)


def test_slam_2d_max_range_no_hit():
    grid = OccupancyGrid2D(width=20, height=20, resolution=1.0)
    slam = Slam2D(grid=grid, max_range=5.0)
    slam.update_scan((0.5, 0.5, 0.0), [(0.0, 5.0)])
    assert slam.occupied_cells(threshold=0.6) == []
