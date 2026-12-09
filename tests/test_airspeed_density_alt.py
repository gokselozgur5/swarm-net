"""Unit tests for ISA air density, density altitude, and TAS conversion."""

import math
import pytest

from swarm_net.airspeed_density_alt import (
    AirDataSample,
    ISA_RHO0_KG_M3,
    ISA_SEA_LEVEL_PRESSURE_PA,
    ISA_SEA_LEVEL_TEMP_K,
    evaluate_air_data,
)


def test_sea_level_isa_nominal() -> None:
    sample = AirDataSample(
        static_pressure_pa=ISA_SEA_LEVEL_PRESSURE_PA,
        oat_kelvin=ISA_SEA_LEVEL_TEMP_K,
        ias_mps=30.0,
    )
    res = evaluate_air_data(sample)
    assert math.isclose(res.air_density_kg_m3, ISA_RHO0_KG_M3, abs_tol=1e-3)
    assert abs(res.density_altitude_m) < 1.0
    assert math.isclose(res.tas_mps, 30.0, abs_tol=0.02)


def test_hot_high_increases_density_altitude_and_tas() -> None:
    sample = AirDataSample(static_pressure_pa=80_000.0, oat_kelvin=303.15, ias_mps=25.0)
    res = evaluate_air_data(sample)
    assert res.air_density_kg_m3 < ISA_RHO0_KG_M3
    assert res.density_altitude_m > 2_000.0
    assert res.tas_mps > sample.ias_mps


@pytest.mark.parametrize(
    "sample",
    [
        AirDataSample(static_pressure_pa=0.0, oat_kelvin=288.15, ias_mps=20.0),
        AirDataSample(static_pressure_pa=math.inf, oat_kelvin=288.15, ias_mps=20.0),
        AirDataSample(static_pressure_pa=101_325.0, oat_kelvin=math.nan, ias_mps=20.0),
        AirDataSample(static_pressure_pa=101_325.0, oat_kelvin=-5.0, ias_mps=20.0),
        AirDataSample(static_pressure_pa=101_325.0, oat_kelvin=288.15, ias_mps=-1.0),
    ],
)
def test_rejects_invalid_inputs(sample: AirDataSample) -> None:
    with pytest.raises(ValueError):
        evaluate_air_data(sample)
