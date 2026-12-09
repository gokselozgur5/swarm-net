import math
import pytest

from swarm_net.lidar_voxel_filter import Point3D, VoxelConfig, downsample_voxel_grid


@pytest.mark.parametrize("bad_size", [0.0, -0.5, math.nan, math.inf])
def test_rejects_invalid_voxel_size(bad_size: float) -> None:
    with pytest.raises(ValueError):
        downsample_voxel_grid([Point3D(0.0, 0.0, 0.0)], VoxelConfig(bad_size))


def test_downsamples_centroids_and_filters_non_finite() -> None:
    pts = [
        Point3D(0.1, 0.2, 0.3),
        Point3D(0.3, 0.4, 0.5),
        Point3D(math.nan, 0.0, 0.0),
        Point3D(1.5, 1.5, math.inf),
        Point3D(1.2, 1.4, 1.6),
    ]
    out = downsample_voxel_grid(pts, VoxelConfig(1.0))
    assert len(out) == 2
    assert (out[0].x, out[0].y, out[0].z) == pytest.approx((0.2, 0.3, 0.4))
    assert out[1] == Point3D(1.2, 1.4, 1.6)


def test_empty_input_returns_empty() -> None:
    assert downsample_voxel_grid([], VoxelConfig(0.5)) == []
