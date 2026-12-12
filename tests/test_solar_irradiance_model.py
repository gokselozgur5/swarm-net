"""Unit tests for clear-sky solar irradiance and UAV wing power harvest estimator."""

import math
import pytest

from swarm_net.solar_irradiance_model import (
    SolarConfig,
    air_mass_kasten_young,
    estimate_solar_harvest,
    incidence_cosine,
)


def test_zenith_harvest_is_positive_and_bounded() -> None:
    est = estimate_solar_harvest(SolarConfig(), 90.0)
    assert abs(est.air_mass - 1.0) < 0.01
    assert 900.0 < est.dni_wm2 < 1000.0
    assert abs(est.incidence_cosine - 1.0) < 1e-9
    assert est.harvest_power_w > 200.0


def test_night_elevation_yields_zero_harvest() -> None:
    est = estimate_solar_harvest(SolarConfig(), -5.0)
    assert est.dni_wm2 == 0.0
    assert est.harvest_power_w == 0.0


def test_invalid_inputs_raise_value_error() -> None:
    with pytest.raises(ValueError):
        estimate_solar_harvest(SolarConfig(wing_area_m2=0.0), 45.0)
    with pytest.raises(ValueError):
        estimate_solar_harvest(SolarConfig(panel_efficiency=1.2), 45.0)
    with pytest.raises(ValueError):
        estimate_solar_harvest(SolarConfig(), math.nan)


def test_non_finite_elevation_and_tilt_are_rejected() -> None:
    with pytest.raises(ValueError):
        air_mass_kasten_young(math.nan)
    with pytest.raises(ValueError):
        air_mass_kasten_young(math.inf)
    with pytest.raises(ValueError):
        incidence_cosine(math.nan, 0.0)
    with pytest.raises(ValueError):
        incidence_cosine(45.0, math.nan)
    assert abs(air_mass_kasten_young(90.0) - 0.9997119918558381) < 1e-12
    assert incidence_cosine(-1.0, 0.0) == 0.0
    cos = incidence_cosine(45.0, 0.0)
    assert abs(cos - math.sin(math.radians(45.0))) < 1e-12
