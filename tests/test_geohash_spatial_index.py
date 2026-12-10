import math

import pytest

from swarm_net.geohash_spatial_index import (
    GridConfig,
    GridPoint,
    neighbors,
    validate_grid,
)

OK = GridConfig(cell_size_m=1.0)


def _point(point_id: int, x_m: float, y_m: float) -> GridPoint:
    return GridPoint(id=point_id, x_m=x_m, y_m=y_m)


def _sample() -> list[GridPoint]:
    return [_point(1, 0.0, 0.0), _point(2, 3.0, 0.0), _point(3, 10.0, 0.0)]


def test_rejects_bad_inputs() -> None:
    with pytest.raises(ValueError):
        validate_grid(GridConfig(cell_size_m=0.0), [], 1.0)
    with pytest.raises(ValueError):
        validate_grid(OK, [_point(1, math.nan, 0.0)], 1.0)
    with pytest.raises(ValueError):
        validate_grid(OK, [_point(1, 0.0, 0.0), _point(1, 1.0, 0.0)], 1.0)
    with pytest.raises(ValueError):
        validate_grid(OK, [_point(1, 0.0, 0.0)], -1.0)
    with pytest.raises(ValueError):
        neighbors(OK, [_point(1, 0.0, 0.0)], 9, 1.0)


def test_radius_five_returns_only_near_id() -> None:
    assert neighbors(OK, _sample(), 1, 5.0) == [2]


def test_radius_ten_returns_both_ids() -> None:
    assert neighbors(OK, _sample(), 1, 10.0) == [2, 3]


def test_zero_radius_excludes_others() -> None:
    assert neighbors(OK, _sample(), 2, 0.0) == []
