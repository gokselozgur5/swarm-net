"""Unit tests for terrain-referenced navigation height-matching filter."""

import math
import pytest

from swarm_net.terrain_nav import TerrainMap, TerrainNavFilter


def _sample_terrain() -> TerrainMap:
    grid = [[float(x + 2 * y) for x in range(20)] for y in range(20)]
    return TerrainMap(grid=grid, resolution=1.0)


def test_height_at_snaps_cell_ratio_an_ulp_off_an_integer() -> None:
    row = [0.0, 10.0, 20.0, 30.0, 40.0, 50.0]
    tmap = TerrainMap([row, row], resolution=0.1)
    assert tmap.height_at(0.3, 0.0) == 30.0
    assert tmap.height_at(0.1 + 0.1 + 0.1, 0.0) == 30.0
    assert tmap.height_at(0.2, 0.0) == 20.0
    assert tmap.height_at(0.25, 0.0) == 25.0
    assert tmap.height_at(0.4, 0.0) == 40.0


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


def test_filter_skips_nan_measurements_and_converges() -> None:
    tmap = _sample_terrain()
    trn = TerrainNavFilter(tmap, init_x=10.0, init_y=10.0, init_std=1.0, num_particles=100, seed=3)
    trn.update(baro_alt=100.0, radar_agl=math.nan)
    trn.update(baro_alt=math.nan, radar_agl=10.0)
    trn.update(baro_alt=100.0, radar_agl=10.0, meas_std=math.nan)
    tx, ty = 10.0, 10.0
    for _ in range(10):
        tx += 0.4
        ty += 0.2
        trn.predict(0.4, 0.2, process_std=0.15)
        baro = 100.0
        trn.update(baro_alt=baro, radar_agl=baro - tmap.height_at(tx, ty), meas_std=0.6)
    ex, ey, spread = trn.estimate()
    assert all(math.isfinite(v) for v in (ex, ey, spread))
    assert math.hypot(ex - tx, ey - ty) < 1.5


def test_filter_skips_non_finite_predict_displacement() -> None:
    tmap = _sample_terrain()
    trn = TerrainNavFilter(tmap, init_x=10.0, init_y=10.0, init_std=1.0, num_particles=50, seed=3)
    trn.predict(math.nan, 0.0)
    trn.predict(0.0, math.inf)
    trn.update(baro_alt=100.0, radar_agl=100.0 - tmap.height_at(10.0, 10.0))
    ex, ey, spread = trn.estimate()
    assert all(math.isfinite(v) for v in (ex, ey, spread))


def test_terrain_map_rejects_invalid_resolution_and_non_finite_coords() -> None:
    for bad_res in (0.0, -1.0, math.nan, math.inf):
        bad_map = TerrainMap(grid=[[1.0, 2.0], [3.0, 4.0]], resolution=bad_res)
        try:
            bad_map.height_at(0.5, 0.5)
            raise AssertionError(f"Expected ValueError for resolution={bad_res}")
        except ValueError:
            pass
    good_map = TerrainMap(grid=[[1.0, 2.0], [3.0, 4.0]], resolution=1.0)
    for bx, by in ((math.nan, 0.5), (0.5, math.inf)):
        try:
            good_map.height_at(bx, by)
            raise AssertionError(f"Expected ValueError for ({bx}, {by})")
        except ValueError:
            pass


def test_filter_rejects_particle_weight_at_or_below_weight_floor() -> None:
    terrain = TerrainMap([[0.0, 0.0], [0.0, 0.0]])

    def run_update(weight: float) -> tuple[float, float, float]:
        f = TerrainNavFilter(terrain, 0.0, 0.0, init_std=0.0, num_particles=2, seed=0)
        f.particles = [[0.0, 0.0, weight], [10.0, 0.0, 0.0]]
        f.update(0.0, 0.0, 1.0)
        return f.estimate()

    assert run_update(0.0) == (5.0, 0.0, 5.0)

    with pytest.raises(ValueError, match="particle weight must exceed 1e-12"):
        run_update(1e-12)

    assert run_update(1.000001e-12) == (0.0, 0.0, 0.0)
    assert run_update(1e-11) == (0.0, 0.0, 0.0)


def test_estimate_reports_equal_particle_x() -> None:
    terrain = TerrainMap([[0.0]], resolution=1.0)
    filt = TerrainNavFilter(terrain, init_x=0.0, init_y=0.0, num_particles=1)
    filt.particles = [[1.0, 0.0, 0.1]] * 10
    assert filt.estimate()[0] == 1.0
    filt.particles = [[3.7, 0.0, 0.1]] * 10
    assert filt.estimate()[0] == 3.7
    filt.particles = [[0.1, 0.0, 1.0]]
    assert filt.estimate()[0] == 0.1
    filt.particles = [[0.1, 0.0, 0.5], [0.2, 0.0, 0.5]]
    assert filt.estimate()[0] == 0.15000000000000002


def test_estimate_reports_equal_particle_y() -> None:
    terrain = TerrainMap([[0.0]], resolution=1.0)
    filt = TerrainNavFilter(terrain, init_x=0.0, init_y=0.0, num_particles=1)
    filt.particles = [[0.0, 1.0, 0.1] for _ in range(10)]
    assert filt.estimate()[1] == 1.0
    filt.particles = [[0.0, 3.7, 0.1] for _ in range(10)]
    assert filt.estimate()[1] == 3.7
    filt.particles = [[0.0, 0.1, 1.0]]
    assert filt.estimate()[1] == 0.1
    filt.particles = [[0.0, 0.1, 0.5], [0.0, 0.2, 0.5]]
    assert filt.estimate()[1] == 0.15000000000000002


def test_fresh_particle_weights_sum_to_one() -> None:
    terrain = TerrainMap([[0.0]])
    common = dict(init_x=0.0, init_y=0.0, init_std=0.0, seed=1)
    f10 = TerrainNavFilter(terrain, **common, num_particles=10)
    assert sum(p[2] for p in f10.particles) == 1.0
    f9 = TerrainNavFilter(terrain, **common, num_particles=9)
    assert sum(p[2] for p in f9.particles) == 1.0
    f4 = TerrainNavFilter(terrain, **common, num_particles=4)
    assert all(p[2] == 0.25 for p in f4.particles)
    f1 = TerrainNavFilter(terrain, **common, num_particles=1)
    assert f1.particles[0][2] == 1.0


def test_reset_particle_weights_sum_to_one() -> None:
    terrain = TerrainMap([[0.0]])
    common = dict(init_x=0.0, init_y=0.0, init_std=0.0, seed=1)
    for num_particles in (10, 9, 4, 1):
        filt = TerrainNavFilter(terrain, **common, num_particles=num_particles)
        for p in filt.particles:
            p[2] = 0.0
        filt.update(0.0, 0.0, 1.0)
        if num_particles in (10, 9):
            assert sum(p[2] for p in filt.particles) == 1.0
        elif num_particles == 4:
            assert all(p[2] == 0.25 for p in filt.particles)
        else:
            assert filt.particles[0][2] == 1.0