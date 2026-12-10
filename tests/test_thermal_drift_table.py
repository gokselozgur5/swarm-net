import math
import pytest

from swarm_net.thermal_drift_table import ThermalDriftPoint, ThermalDriftTable


def _sample_table() -> ThermalDriftTable:
    return ThermalDriftTable(
        [
            ThermalDriftPoint(-10.0, -0.2),
            ThermalDriftPoint(10.0, 0.2),
            ThermalDriftPoint(30.0, 1.0),
        ]
    )


def test_rejects_invalid_tables() -> None:
    with pytest.raises(ValueError):
        ThermalDriftTable([])
    with pytest.raises(ValueError):
        ThermalDriftTable([ThermalDriftPoint(10.0, 0.1), ThermalDriftPoint(10.0, 0.2)])
    with pytest.raises(ValueError):
        ThermalDriftTable([ThermalDriftPoint(math.nan, 0.0), ThermalDriftPoint(20.0, 0.1)])
    with pytest.raises(ValueError):
        ThermalDriftTable([ThermalDriftPoint(0.0, math.inf), ThermalDriftPoint(20.0, 0.1)])


def test_interpolates_clamps_corrects_and_checks_residual() -> None:
    tbl = _sample_table()
    assert tbl.bias_at(-25.0) == pytest.approx(-0.2)
    assert tbl.bias_at(0.0) == pytest.approx(0.0)
    assert tbl.bias_at(20.0) == pytest.approx(0.6)
    assert tbl.bias_at(50.0) == pytest.approx(1.0)
    assert tbl.correct(10.6, 20.0) == pytest.approx(10.0)
    res = tbl.max_residual([ThermalDriftPoint(20.0, 0.65)])
    assert res == pytest.approx(0.05)


def test_rejects_non_finite_queries() -> None:
    tbl = _sample_table()
    with pytest.raises(ValueError):
        tbl.bias_at(math.nan)
    with pytest.raises(ValueError):
        tbl.correct(math.inf, 10.0)
    with pytest.raises(ValueError):
        tbl.max_residual([ThermalDriftPoint(10.0, math.nan)])
