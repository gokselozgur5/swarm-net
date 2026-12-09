"""Propeller advance-ratio, thrust, shaft power, and efficiency estimator."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class PropellerConfig:
    """Configuration parameters for a UAV propeller."""

    diameter_m: float
    ct: float
    cp: float


@dataclass(frozen=True)
class PropellerState:
    """Operating state for propeller performance estimation."""

    rpm: float
    airspeed_mps: float
    air_density_kg_m3: float


@dataclass(frozen=True)
class PropellerEstimate:
    """Estimated propeller propulsion metrics."""

    advance_ratio: float
    thrust_n: float
    shaft_power_w: float
    efficiency: float


def validate_inputs(config: PropellerConfig, state: PropellerState) -> None:
    """Validate propeller configuration and operating state."""
    if not math.isfinite(config.diameter_m) or config.diameter_m <= 0.0:
        raise ValueError("diameter_m must be finite and positive")
    if not math.isfinite(state.rpm) or state.rpm <= 0.0:
        raise ValueError("rpm must be finite and positive")
    if not math.isfinite(state.air_density_kg_m3) or state.air_density_kg_m3 <= 0.0:
        raise ValueError("air_density_kg_m3 must be finite and positive")
    if not math.isfinite(state.airspeed_mps) or state.airspeed_mps < 0.0:
        raise ValueError("airspeed_mps must be finite and non-negative")
    if not math.isfinite(config.ct) or not math.isfinite(config.cp) or config.ct < 0.0 or config.cp <= 0.0:
        raise ValueError("ct must be >= 0 and cp must be > 0 and finite")


def estimate_propeller_performance(config: PropellerConfig, state: PropellerState) -> PropellerEstimate:
    """Estimate advance ratio J, thrust (N), shaft power (W), and propulsive efficiency."""
    validate_inputs(config, state)
    n_rps = state.rpm / 60.0
    d = config.diameter_m
    advance_ratio = state.airspeed_mps / (n_rps * d)
    thrust_n = config.ct * state.air_density_kg_m3 * (n_rps**2) * (d**4)
    shaft_power_w = config.cp * state.air_density_kg_m3 * (n_rps**3) * (d**5)
    efficiency = (thrust_n * state.airspeed_mps) / shaft_power_w if shaft_power_w > 0.0 else 0.0
    return PropellerEstimate(advance_ratio=advance_ratio, thrust_n=thrust_n, shaft_power_w=shaft_power_w, efficiency=efficiency)
