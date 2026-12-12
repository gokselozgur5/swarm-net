import math
import pytest

from swarm_net.lidar_ground_ransac import GroundPlane, fit_ground_ransac, fit_plane_triplet


def test_rejects_insufficient_and_non_finite_points() -> None:
    with pytest.raises(ValueError, match="at least 3"):
        fit_ground_ransac([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]])
    with pytest.raises(ValueError, match="finite"):
        fit_ground_ransac([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, math.nan, 0.0]])
    with pytest.raises(ValueError, match="finite"):
        fit_ground_ransac([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, math.inf, 0.0]])


def test_rejects_triangle_norm_at_or_below_1e_12() -> None:
    assert fit_plane_triplet((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 0.0)) is None
    with pytest.raises(ValueError, match="triangle norm must exceed 1e-12"):
        fit_plane_triplet((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1e-12, 0.0))
    expected = GroundPlane(normal=(0.0, 0.0, 1.0), d=0.0)
    for height in (1.000001e-12, 1e-10):
        plane = fit_plane_triplet((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, height, 0.0))
        assert plane == expected
        assert plane == GroundPlane(normal=(0.0, 0.0, 1.0), d=-0.0)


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
