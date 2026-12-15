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


def test_sea_level_density_is_the_constant() -> None:
    """Sea-level zero offset returns the canonical constant exactly."""
    assert isa_air_density(0.0) == ISA_SEA_LEVEL_DENSITY
    assert density_ratio(0.0) == 1.0
    assert isa_air_density(1000.0) != ISA_SEA_LEVEL_DENSITY
    assert isa_air_density(0.0, 1.0) != ISA_SEA_LEVEL_DENSITY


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


def test_thrust_and_power_scale_with_altitude_and_airspeed() -> None:
    """Altitude lowers max thrust while increasing hover power; cruise is continuous."""
    cfg = PropulsionConfig(mass_kg=2.0, sea_level_max_thrust_n=40.0)
    assert max_thrust_at_altitude(cfg, 4000.0) == pytest.approx(40.0 * density_ratio(4000.0))
    assert thrust_to_weight_at_altitude(cfg, 4000.0) < thrust_to_weight_at_altitude(cfg, 0.0)
    p_sl = hover_power_watts(cfg, 0.0)
    p_hi = hover_power_watts(cfg, 4000.0)
    assert p_hi > p_sl
    assert cruise_power_watts(cfg, 0.0, 2000.0) == pytest.approx(hover_power_watts(cfg, 2000.0))
    assert cruise_power_watts(cfg, 22.0, 0.0) > p_sl
    with pytest.raises(ValueError):
        cruise_power_watts(cfg, -1.0)


def test_endurance_performance_snapshot_and_service_ceiling() -> None:
    """Endurance drops at altitude; service ceiling respects T/W and power limits."""
    cfg = PropulsionConfig(mass_kg=2.0, sea_level_max_thrust_n=40.0, min_thrust_to_weight=1.4)
    est_sl = estimate_propeller_performance(cfg, airspeed_mps=10.0, altitude_m=0.0)
    est_hi = estimate_propeller_performance(cfg, airspeed_mps=10.0, altitude_m=4500.0)
    assert est_sl.operable is True
    assert est_hi.endurance_min < est_sl.endurance_min
    assert est_sl.endurance_min == pytest.approx(estimate_endurance_minutes(cfg, 10.0, 0.0))

    ceil_std = solve_service_ceiling(cfg)
    ceil_hot = solve_service_ceiling(cfg, temp_offset_c=20.0)
    ceil_pwr = solve_service_ceiling(cfg, max_power_w=hover_power_watts(cfg, 2000.0))
    assert 2000.0 < ceil_std < 8000.0
    assert ceil_hot < ceil_std
    assert ceil_pwr == pytest.approx(2000.0, abs=1.0)
    assert thrust_to_weight_at_altitude(cfg, ceil_std) == pytest.approx(cfg.min_thrust_to_weight, rel=1e-4)

    underpowered = PropulsionConfig(mass_kg=3.0, sea_level_max_thrust_n=30.0, min_thrust_to_weight=1.3)
    assert solve_service_ceiling(underpowered) == 0.0
