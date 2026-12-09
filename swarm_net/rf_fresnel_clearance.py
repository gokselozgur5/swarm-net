"""RF first Fresnel zone radius, Earth-bulge drop, and 60% clearance margin calculator."""

from dataclasses import dataclass
import math

SPEED_OF_LIGHT_MPS = 299_792_458.0
EARTH_RADIUS_M = 6_371_000.0
MIN_CLEARANCE_FRACTION = 0.60


@dataclass(frozen=True)
class FresnelConfig:
    """Input parameters for an RF link Fresnel clearance evaluation."""

    frequency_hz: float
    d1_m: float
    d2_m: float
    obstacle_clearance_m: float
    k_factor: float = 4.0 / 3.0


@dataclass(frozen=True)
class FresnelResult:
    """Computed Fresnel zone radius, Earth-bulge drop, and clearance margin."""

    radius_m: float
    earth_bulge_m: float
    required_clearance_m: float
    effective_clearance_m: float
    clearance_ratio: float
    has_60pct_clearance: bool


def compute_fresnel_clearance(cfg: FresnelConfig) -> FresnelResult:
    """Compute first Fresnel zone radius, Earth-bulge drop, and 60% clearance margin."""
    if not math.isfinite(cfg.frequency_hz) or cfg.frequency_hz <= 0.0:
        raise ValueError("frequency_hz must be finite and positive")
    if not (math.isfinite(cfg.d1_m) and cfg.d1_m > 0.0 and math.isfinite(cfg.d2_m) and cfg.d2_m > 0.0):
        raise ValueError("d1_m and d2_m must be finite and positive")
    if not math.isfinite(cfg.obstacle_clearance_m):
        raise ValueError("obstacle_clearance_m must be finite")
    if not math.isfinite(cfg.k_factor) or cfg.k_factor <= 0.0:
        raise ValueError("k_factor must be finite and positive")

    wavelength_m = SPEED_OF_LIGHT_MPS / cfg.frequency_hz
    radius_m = math.sqrt(wavelength_m * cfg.d1_m * cfg.d2_m / (cfg.d1_m + cfg.d2_m))
    earth_bulge_m = (cfg.d1_m * cfg.d2_m) / (2.0 * cfg.k_factor * EARTH_RADIUS_M)
    required_clearance_m = MIN_CLEARANCE_FRACTION * radius_m
    effective_clearance_m = cfg.obstacle_clearance_m - earth_bulge_m
    clearance_ratio = effective_clearance_m / radius_m
    return FresnelResult(
        radius_m=radius_m,
        earth_bulge_m=earth_bulge_m,
        required_clearance_m=required_clearance_m,
        effective_clearance_m=effective_clearance_m,
        clearance_ratio=clearance_ratio,
        has_60pct_clearance=clearance_ratio >= MIN_CLEARANCE_FRACTION,
    )
