"""Unit tests for swarm_net.baro_temp_lapse."""

import math
import pytest

from swarm_net.baro_temp_lapse import (
    G0,
    R_AIR,
    BaroTempLapseConfig,
    pressure_to_msl_m,
)


def test_sea_level_returns_zero() -> None:
    assert abs(pressure_to_msl_m(101_325.0)) < 1e-9


def test_isa_troposphere_matches_reference() -> None:
    alt = pressure_to_msl_m(54_048.0)
    assert abs(alt - 5000.0) < 2.0


def test_isothermal_branch_matches_hypsometric_formula() -> None:
    cfg = BaroTempLapseConfig(lapse_rate_k_per_m=0.0)
    alt = pressure_to_msl_m(50_662.5, cfg)
    expected = (R_AIR * 288.15 / G0) * math.log(2.0)
    assert abs(alt - expected) < 1e-6


@pytest.mark.parametrize(
    ("pressure", "cfg"),
    [
        (math.nan, BaroTempLapseConfig()),
        (math.inf, BaroTempLapseConfig()),
        (0.0, BaroTempLapseConfig()),
        (-100.0, BaroTempLapseConfig()),
        (101_325.0, BaroTempLapseConfig(ref_temp_k=0.0)),
    ],
)
def test_rejects_invalid_inputs(pressure: float, cfg: BaroTempLapseConfig) -> None:
    with pytest.raises(ValueError):
        pressure_to_msl_m(pressure, cfg)
