"""Unit tests for terrain-referenced navigation height-matching filter."""

import math
import pytest

from swarm_net.terrain_nav import TerrainMap, TerrainNavFilter


def _sample_terrain() -> TerrainMap:
    grid = [[float(x + 2 * y) for x in range(20)] for y in range(20)]
    return TerrainMap(grid=grid, resolution=1.0)


def test_terrain_map_bilinear_interpolation() -> None:
    tmap = _sample_terrain()
    assert tmap.height_at(3.0, 4.0) == pytest.approx(11.0)
    assert tmap.height_at(2.5, 1.5) == pytest.approx(5.5)


def test_terrain_map_empty_raises() -> None:
    with pytest.raises(ValueError):
        TerrainMap(grid=[]).height_at(0.0, 0.0)


def test_filter_converges_to_true_trajectory() -> None:
    tmap = _sample_terrain()
    trn = TerrainNavFilter(tmap, init_x=8.0, init_y=8.0, init_std=3.0, num_particles=300, seed=7)
    tx, ty = 10.0, 10.0
    for _ in range(15):
        tx += 0.4
        ty += 0.2
        trn.predict(0.4, 0.2, process_std=0.15)
        baro = 100.0
        agl = baro - tmap.height_at(tx, ty)
        trn.update(baro_alt=baro, radar_agl=agl, meas_std=0.6)
    ex, ey, spread = trn.estimate()
    assert math.hypot(ex - tx, ey - ty) < 1.5
    assert spread < 4.0


def test_filter_recovers_from_outlier_measurement() -> None:
    tmap = _sample_terrain()
    trn = TerrainNavFilter(tmap, init_x=5.0, init_y=5.0, init_std=1.0, num_particles=100, seed=1)
    trn.update(baro_alt=1000.0, radar_agl=10.0, meas_std=0.5)
    ex, ey, _ = trn.estimate()
    assert math.isfinite(ex) and math.isfinite(ey)
