"""Unit tests for altitude density-corrected propeller efficiency estimator."""

import math
import pytest

from swarm_net.propeller_efficiency import (
    ISA_SEA_LEVEL_DENSITY,
    PropulsionConfig,
    cruise_power_watts,
    density_ratio,
    estimate_endurance_minutes,
    estimate_propeller_performance,
    hover_power_watts,
    isa_air_density,
    max_thrust_at_altitude,
    solve_service_ceiling,
    thrust_to_weight_at_altitude,
)


def test_isa_air_density_and_ratio_across_layers() -> None:
    """ISA density matches sea level, 5 km troposphere, and 15 km stratosphere."""
    assert isa_air_density(0.0) == pytest.approx(ISA_SEA_LEVEL_DENSITY, rel=1e-4)
    assert density_ratio(0.0) == pytest.approx(1.0, rel=1e-4)
    assert isa_air_density(5000.0) == pytest.approx(0.7364, rel=1e-3)
    assert isa_air_density(15000.0) == pytest.approx(0.1948, rel=1e-2)
    assert isa_air_density(2000.0, temp_offset_c=20.0) < isa_air_density(2000.0)


def test_validation_rejects_bad_atmosphere_and_config_inputs() -> None:
    """Out-of-range altitudes, NaNs, and invalid PropulsionConfig raise."""
    with pytest.raises(ValueError):
        isa_air_density(-600.0)
    with pytest.raises(ValueError):
        isa_air_density(25000.0)
    with pytest.raises(ValueError):
        isa_air_density(0.0, temp_offset_c=math.nan)
    with pytest.raises(ValueError):
        PropulsionConfig(mass_kg=0.0)
    with pytest.raises(ValueError):
        PropulsionConfig(mass_kg=2.0, figure_of_merit=1.2)
    with pytest.raises(ValueError):
        PropulsionConfig(mass_kg=2.0, min_thrust_to_weight=0.9)
