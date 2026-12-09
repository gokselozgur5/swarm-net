"""Unpowered fixed-wing emergency glide-slope reachability cone calculator."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class GlideSlopeConfig:
    """Configuration for unpowered fixed-wing glide calculations."""

    ld_ratio: float
    airspeed_mps: float
    headwind_mps: float = 0.0


@dataclass(frozen=True)
class GlideSlopeResult:
    """Result of a glide-slope reachability and margin evaluation."""

    glide_range_m: float
    required_altitude_m: float
    arrival_margin_m: float
    reachable: bool


def evaluate_glide_cone(
    cfg: GlideSlopeConfig,
    altitude_m: float,
    target_distance_m: float,
) -> GlideSlopeResult:
    """Compute wind-adjusted glide range, required altitude, and arrival margin."""
    if not math.isfinite(cfg.ld_ratio) or cfg.ld_ratio <= 0.0:
        raise ValueError("ld_ratio must be finite and positive")
    if not math.isfinite(cfg.airspeed_mps) or cfg.airspeed_mps <= 0.0:
        raise ValueError("airspeed_mps must be finite and positive")
    if not math.isfinite(cfg.headwind_mps):
        raise ValueError("headwind_mps must be finite")
    if not math.isfinite(altitude_m) or altitude_m <= 0.0:
        raise ValueError("altitude_m must be finite and positive")
    if not math.isfinite(target_distance_m) or target_distance_m < 0.0:
        raise ValueError("target_distance_m must be finite and non-negative")

    groundspeed = max(0.0, cfg.airspeed_mps - cfg.headwind_mps)
    sink_rate = cfg.airspeed_mps / cfg.ld_ratio
    glide_range_m = altitude_m * (groundspeed / sink_rate)

    if target_distance_m == 0.0:
        required_altitude_m = 0.0
    elif groundspeed <= 0.0:
        required_altitude_m = math.inf
    else:
        required_altitude_m = target_distance_m * sink_rate / groundspeed

    arrival_margin_m = altitude_m - required_altitude_m
    return GlideSlopeResult(
        glide_range_m=glide_range_m,
        required_altitude_m=required_altitude_m,
        arrival_margin_m=arrival_margin_m,
        reachable=arrival_margin_m >= 0.0,
    )
