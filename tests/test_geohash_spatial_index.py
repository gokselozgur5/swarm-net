import math
import pytest

from swarm_net.geohash_spatial_index import GeohashSpatialIndex


def test_rejects_invalid_inputs() -> None:
    with pytest.raises(ValueError):
        GeohashSpatialIndex(0.0)
    with pytest.raises(ValueError):
        GeohashSpatialIndex(math.nan)

    idx = GeohashSpatialIndex(10.0)
    with pytest.raises(ValueError):
        idx.insert(1, math.inf, 0.0)
    with pytest.raises(ValueError):
        idx.query_radius(0.0, 0.0, -1.0)


def test_finds_neighbors_across_cell_boundaries() -> None:
    idx = GeohashSpatialIndex(10.0)
    idx.insert(1, 9.5, 9.5)
    idx.insert(2, 10.5, 10.5)
    idx.insert(3, 30.0, 30.0)

    assert idx.query_radius(10.0, 10.0, 2.0) == [1, 2]
    idx.clear()
    assert idx.query_radius(10.0, 10.0, 50.0) == []
