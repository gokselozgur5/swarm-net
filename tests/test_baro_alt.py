"""Unit tests for barometric altitude and QNH/temp-compensated variometer."""

import pytest

from swarm_net.baro_alt import (
    ISA_SEA_LEVEL_HPA,
    BaroConfig,
    Variometer,
    pressure_to_altitude,
)


def test_isa_sea_level_altitude_is_zero():
    assert pressure_to_altitude(ISA_SEA_LEVEL_HPA, ISA_SEA_LEVEL_HPA, 15.0) == pytest.approx(0.0, abs=1e-6)


def test_lower_pressure_gives_higher_altitude():
    alt = pressure_to_altitude(900.0, ISA_SEA_LEVEL_HPA, 15.0)
    assert 950.0 < alt < 1050.0


def test_temperature_compensation_increases_altitude_in_warm_air():
    cold_alt = pressure_to_altitude(950.0, ISA_SEA_LEVEL_HPA, -10.0)
    warm_alt = pressure_to_altitude(950.0, ISA_SEA_LEVEL_HPA, 35.0)
    assert warm_alt > cold_alt


def test_variometer_climb_and_descent_and_reset():
    vario = Variometer(BaroConfig(qnh_hpa=1013.25, vario_alpha=0.5))
    r1 = vario.update(1013.25, 15.0, dt_s=1.0)
    assert r1.vertical_speed_mps == pytest.approx(0.0)

    r2 = vario.update(1001.25, 15.0, dt_s=1.0)
    assert r2.altitude_m > r1.altitude_m
    assert r2.vertical_speed_mps > 0.0

    vario.reset()
    r3 = vario.update(1001.25, 15.0, dt_s=1.0)
    assert r3.vertical_speed_mps == pytest.approx(0.0)


def test_invalid_inputs_raise_value_error():
    vario = Variometer()
    with pytest.raises(ValueError):
        pressure_to_altitude(0.0)
    with pytest.raises(ValueError):
        vario.set_qnh(-5.0)
    with pytest.raises(ValueError):
        vario.update(1013.25, 15.0, dt_s=0.0)
