import math
import pytest

from swarm_net.lidar_ground_ransac import fit_ground_ransac


def test_rejects_insufficient_and_non_finite_points() -> None:
    with pytest.raises(ValueError, match="at least 3"):
        fit_ground_ransac([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]])
    with pytest.raises(ValueError, match="finite"):
        fit_ground_ransac([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, math.nan, 0.0]])
    with pytest.raises(ValueError, match="finite"):
        fit_ground_ransac([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, math.inf, 0.0]])


def test_rejects_collinear_points() -> None:
    with pytest.raises(ValueError, match="no valid ground plane"):
        fit_ground_ransac([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]])


def test_partitions_ground_and_obstacles_deterministically() -> None:
    pts = [
        [0.0, 0.0, 0.0],
        [2.0, 0.0, 0.02],
        [0.0, 2.0, -0.02],
        [2.0, 2.0, 0.01],
        [1.0, 1.0, 2.5],
    ]
    res = fit_ground_ransac(pts, distance_threshold=0.15, min_up_cos=0.9)
    assert res.plane.normal[2] > 0.95
    assert res.inlier_indices == [0, 1, 2, 3]
    assert res.obstacle_indices == [4]
