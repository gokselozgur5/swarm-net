import math
import pytest
from swarm_net.geoid_undulation_grid import GeoidUndulationGrid


def _sample_grid() -> GeoidUndulationGrid:
    return GeoidUndulationGrid.from_sequence(40.0, 28.0, 1.0, 2, 2, [35.0, 37.0, 39.0, 41.0])


def test_bilinear_lookup_and_corners() -> None:
    g = _sample_grid()
    assert g.undulation_m(40.0, 28.0) == pytest.approx(35.0)
    assert g.undulation_m(41.0, 29.0) == pytest.approx(41.0)
    assert g.undulation_m(40.5, 28.5) == pytest.approx(38.0)


def test_hae_msl_roundtrip() -> None:
    g = _sample_grid()
    msl = g.hae_to_msl_m(40.5, 28.5, 138.0)
    assert msl == pytest.approx(100.0)
    assert g.msl_to_hae_m(40.5, 28.5, msl) == pytest.approx(138.0)


def test_undulation_snaps_grid_ratio_an_ulp_off_an_integer() -> None:
    values = [10.0 * row for row in range(6) for _col in range(2)]
    g = GeoidUndulationGrid.from_sequence(0.0, 0.0, 0.1, 6, 2, values)
    assert g.undulation_m(0.3, 0.0) == 30.0
    assert g.undulation_m(0.1 + 0.1 + 0.1, 0.0) == 30.0
    assert g.undulation_m(0.2, 0.0) == 20.0
    assert g.undulation_m(0.25, 0.0) == 25.0
    assert g.undulation_m(0.4, 0.0) == 40.0


def test_validation_and_bounds_errors() -> None:
    with pytest.raises(ValueError):
        GeoidUndulationGrid.from_sequence(0.0, 0.0, 1.0, 1, 2, [0.0, 0.0])
    with pytest.raises(ValueError):
        GeoidUndulationGrid.from_sequence(0.0, 0.0, 0.0, 2, 2, [0.0, 0.0, 0.0, 0.0])
    with pytest.raises(ValueError):
        GeoidUndulationGrid.from_sequence(0.0, 0.0, 1.0, 2, 2, [math.nan, 0.0, 0.0, 0.0])
    g = _sample_grid()
    with pytest.raises(ValueError):
        g.undulation_m(39.9, 28.5)
    with pytest.raises(ValueError):
        g.hae_to_msl_m(40.5, 28.5, math.inf)
