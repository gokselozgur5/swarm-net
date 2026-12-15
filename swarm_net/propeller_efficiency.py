"""Altitude density-corrected propeller thrust, power, and endurance estimator."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional

GRAVITY = 9.80665
ISA_SEA_LEVEL_PRESSURE_PA = 101325.0
ISA_SEA_LEVEL_TEMP_K = 288.15
ISA_SEA_LEVEL_DENSITY = 1.225
ISA_LAPSE_RATE_K_PER_M = 0.0065
AIR_GAS_CONSTANT = 287.05287
TROPOPAUSE_ALTITUDE_M = 11000.0
MAX_ISA_ALTITUDE_M = 20000.0


def _require_finite(value: float, name: str) -> None:
    if not math.isfinite(value):
        raise ValueError(f"{name} must be finite")


def isa_air_density(altitude_m: float, temp_offset_c: float = 0.0) -> float:
    """Compute ISA air density (kg/m^3) with optional temperature offset (K/C)."""
    _require_finite(altitude_m, "altitude_m")
    _require_finite(temp_offset_c, "temp_offset_c")
    if altitude_m < -500.0 or altitude_m > MAX_ISA_ALTITUDE_M:
        raise ValueError(f"altitude_m must be in [-500, {MAX_ISA_ALTITUDE_M}]")
    if altitude_m == 0.0 and temp_offset_c == 0.0:
        return ISA_SEA_LEVEL_DENSITY
    exponent = GRAVITY / (AIR_GAS_CONSTANT * ISA_LAPSE_RATE_K_PER_M)
    if altitude_m <= TROPOPAUSE_ALTITUDE_M:
        temp_isa = ISA_SEA_LEVEL_TEMP_K - ISA_LAPSE_RATE_K_PER_M * altitude_m
        pressure = ISA_SEA_LEVEL_PRESSURE_PA * (temp_isa / ISA_SEA_LEVEL_TEMP_K) ** exponent
    else:
        t_trop = ISA_SEA_LEVEL_TEMP_K - ISA_LAPSE_RATE_K_PER_M * TROPOPAUSE_ALTITUDE_M
        p_trop = ISA_SEA_LEVEL_PRESSURE_PA * (t_trop / ISA_SEA_LEVEL_TEMP_K) ** exponent
        dh = altitude_m - TROPOPAUSE_ALTITUDE_M
        pressure = p_trop * math.exp(-GRAVITY * dh / (AIR_GAS_CONSTANT * t_trop))
        temp_isa = t_trop
    temp_actual = temp_isa + temp_offset_c
    if temp_actual <= 50.0:
        raise ValueError("resulting ambient temperature must exceed 50 K")
    return pressure / (AIR_GAS_CONSTANT * temp_actual)


def density_ratio(altitude_m: float, temp_offset_c: float = 0.0) -> float:
    """Return dimensionless air density ratio sigma = rho / rho_0."""
    return isa_air_density(altitude_m, temp_offset_c) / ISA_SEA_LEVEL_DENSITY


@dataclass(frozen=True)
class PropulsionConfig:
    """Airframe, rotor, and battery configuration for propulsion analysis."""

    mass_kg: float
    rotor_count: int = 4
    rotor_diameter_m: float = 0.38
    sea_level_max_thrust_n: float = 36.0
    figure_of_merit: float = 0.72
    prop_efficiency: float = 0.75
    drivetrain_efficiency: float = 0.85
    parasitic_drag_area_m2: float = 0.06
    battery_energy_wh: float = 220.0
    usable_battery_fraction: float = 0.85
    avionics_power_w: float = 18.0
    min_thrust_to_weight: float = 1.3

    def __post_init__(self) -> None:
        if self.rotor_count < 1:
            raise ValueError("rotor_count must be >= 1")
        for name in ("mass_kg", "rotor_diameter_m", "sea_level_max_thrust_n", "battery_energy_wh"):
            val = getattr(self, name)
            _require_finite(val, name)
            if val <= 0.0:
                raise ValueError(f"{name} must be positive")
        for name in ("figure_of_merit", "prop_efficiency", "drivetrain_efficiency", "usable_battery_fraction"):
            val = getattr(self, name)
            _require_finite(val, name)
            if not (0.0 < val <= 1.0):
                raise ValueError(f"{name} must be in (0, 1]")
        for name in ("parasitic_drag_area_m2", "avionics_power_w"):
            val = getattr(self, name)
            _require_finite(val, name)
            if val < 0.0:
                raise ValueError(f"{name} must be non-negative")
        _require_finite(self.min_thrust_to_weight, "min_thrust_to_weight")
        if self.min_thrust_to_weight < 1.0:
            raise ValueError("min_thrust_to_weight must be >= 1.0")

    @property
    def total_disk_area_m2(self) -> float:
        """Return combined swept disk area (m^2) across all rotors."""
        return self.rotor_count * math.pi * (0.5 * self.rotor_diameter_m) ** 2


def max_thrust_at_altitude(
    config: PropulsionConfig,
    altitude_m: float = 0.0,
    temp_offset_c: float = 0.0,
) -> float:
    """Estimate maximum available total thrust (N) scaled by air density ratio."""
    return config.sea_level_max_thrust_n * density_ratio(altitude_m, temp_offset_c)


def thrust_to_weight_at_altitude(
    config: PropulsionConfig,
    altitude_m: float = 0.0,
    temp_offset_c: float = 0.0,
) -> float:
    """Return density-corrected maximum thrust-to-weight ratio (T/W)."""
    return max_thrust_at_altitude(config, altitude_m, temp_offset_c) / (config.mass_kg * GRAVITY)


def _induced_velocity_forward(v_hover: float, airspeed_mps: float) -> float:
    """Solve Glauert forward-flight induced velocity vi = vh^2 / sqrt(V^2 + vi^2)."""
    if airspeed_mps == 0.0:
        return v_hover
    vi = v_hover
    for _ in range(25):
        next_vi = (v_hover * v_hover) / math.hypot(airspeed_mps, vi)
        if abs(next_vi - vi) <= 1e-9:
            return next_vi
        vi = next_vi
    return vi


def _power_at_density(config: PropulsionConfig, rho: float, airspeed_mps: float) -> float:
    weight_n = config.mass_kg * GRAVITY
    v_hover = math.sqrt(weight_n / (2.0 * rho * config.total_disk_area_m2))
    v_i = _induced_velocity_forward(v_hover, airspeed_mps)
    induced_shaft_w = (weight_n * v_i) / config.figure_of_merit
    parasitic_w = 0.5 * rho * (airspeed_mps ** 3) * config.parasitic_drag_area_m2
    prop_shaft_w = parasitic_w / config.prop_efficiency
    return (induced_shaft_w + prop_shaft_w) / config.drivetrain_efficiency + config.avionics_power_w


def hover_power_watts(
    config: PropulsionConfig,
    altitude_m: float = 0.0,
    temp_offset_c: float = 0.0,
) -> float:
    """Estimate total electrical hover power (W) at altitude using momentum theory."""
    rho = isa_air_density(altitude_m, temp_offset_c)
    return _power_at_density(config, rho, 0.0)


def cruise_power_watts(
    config: PropulsionConfig,
    airspeed_mps: float,
    altitude_m: float = 0.0,
    temp_offset_c: float = 0.0,
) -> float:
    """Estimate total electrical cruise power (W) for forward airspeed and altitude."""
    _require_finite(airspeed_mps, "airspeed_mps")
    if airspeed_mps < 0.0:
        raise ValueError("airspeed_mps must be non-negative")
    rho = isa_air_density(altitude_m, temp_offset_c)
    return _power_at_density(config, rho, airspeed_mps)


@dataclass(frozen=True)
class PropellerEstimate:
    """Density-corrected propeller performance and endurance snapshot."""

    altitude_m: float
    air_density_kg_m3: float
    density_ratio: float
    max_thrust_n: float
    thrust_to_weight: float
    hover_power_w: float
    cruise_power_w: float
    endurance_min: float
    operable: bool


def estimate_endurance_minutes(
    config: PropulsionConfig,
    airspeed_mps: float = 0.0,
    altitude_m: float = 0.0,
    temp_offset_c: float = 0.0,
) -> float:
    """Estimate usable battery flight endurance in minutes."""
    power_w = cruise_power_watts(config, airspeed_mps, altitude_m, temp_offset_c)
    usable_wh = config.battery_energy_wh * config.usable_battery_fraction
    return (usable_wh / power_w) * 60.0


def estimate_propeller_performance(
    config: PropulsionConfig,
    airspeed_mps: float = 0.0,
    altitude_m: float = 0.0,
    temp_offset_c: float = 0.0,
) -> PropellerEstimate:
    """Compute combined thrust, power, endurance, and operability estimate."""
    _require_finite(airspeed_mps, "airspeed_mps")
    if airspeed_mps < 0.0:
        raise ValueError("airspeed_mps must be non-negative")
    rho = isa_air_density(altitude_m, temp_offset_c)
    sigma = rho / ISA_SEA_LEVEL_DENSITY
    thrust_n = config.sea_level_max_thrust_n * sigma
    tw = thrust_n / (config.mass_kg * GRAVITY)
    hover_w = _power_at_density(config, rho, 0.0)
    cruise_w = _power_at_density(config, rho, airspeed_mps)
    endurance_min = (config.battery_energy_wh * config.usable_battery_fraction / cruise_w) * 60.0
    return PropellerEstimate(
        altitude_m, rho, sigma, thrust_n, tw, hover_w, cruise_w, endurance_min,
        tw >= config.min_thrust_to_weight,
    )


def solve_service_ceiling(
    config: PropulsionConfig,
    temp_offset_c: float = 0.0,
    max_power_w: Optional[float] = None,
    min_climb_power_margin_w: float = 0.0,
    airspeed_mps: float = 0.0,
) -> float:
    """Solve maximum operable altitude (m) within [0, MAX_ISA_ALTITUDE_M]."""
    _require_finite(min_climb_power_margin_w, "min_climb_power_margin_w")
    if min_climb_power_margin_w < 0.0:
        raise ValueError("min_climb_power_margin_w must be non-negative")
    if max_power_w is not None:
        _require_finite(max_power_w, "max_power_w")
        if max_power_w <= 0.0:
            raise ValueError("max_power_w must be positive")

    def _operable(alt: float) -> bool:
        if thrust_to_weight_at_altitude(config, alt, temp_offset_c) < config.min_thrust_to_weight:
            return False
        if max_power_w is not None:
            req_w = cruise_power_watts(config, airspeed_mps, alt, temp_offset_c)
            if req_w + min_climb_power_margin_w > max_power_w:
                return False
        return True

    if not _operable(0.0):
        return 0.0
    if _operable(MAX_ISA_ALTITUDE_M):
        return MAX_ISA_ALTITUDE_M
    lo, hi = 0.0, MAX_ISA_ALTITUDE_M
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        if _operable(mid):
            lo = mid
        else:
            hi = mid
    return lo
