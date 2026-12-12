"""Fixed-wing coordinated level turn calculator."""

from dataclasses import dataclass
import math

GRAVITY_MPS2 = 9.80665


@dataclass(frozen=True)
class TurnConfig:
    """Input parameters for a coordinated level turn."""

    airspeed_mps: float
    turn_rate_rps: float
    max_bank_rad: float


@dataclass(frozen=True)
class TurnResult:
    """Output metrics of a coordinated level turn."""

    bank_angle_rad: float
    turn_radius_m: float
    load_factor_g: float
    stall_speed_multiplier: float


def compute_coordinated_turn(cfg: TurnConfig) -> TurnResult:
    """Compute bank angle, turn radius, load factor, and stall-speed multiplier."""
    if not math.isfinite(cfg.airspeed_mps) or cfg.airspeed_mps <= 0.0:
        raise ValueError("airspeed_mps must be finite and positive")
    if not math.isfinite(cfg.turn_rate_rps):
        raise ValueError("turn_rate_rps must be finite")
    if not math.isfinite(cfg.max_bank_rad) or not (0.0 < cfg.max_bank_rad < math.pi / 2.0):
        raise ValueError("max_bank_rad must be finite and in (0, pi/2)")

    raw_bank = math.atan(cfg.airspeed_mps * cfg.turn_rate_rps / GRAVITY_MPS2)
    bank_angle_rad = max(-cfg.max_bank_rad, min(cfg.max_bank_rad, raw_bank))
    load_factor_g = 1.0 / math.cos(bank_angle_rad)
    stall_speed_multiplier = math.sqrt(load_factor_g)
    tan_abs = abs(math.tan(bank_angle_rad))
    if 0.0 < tan_abs < 1e-12:
        raise ValueError("turn tangent must be at least 1e-12")
    turn_radius_m = math.inf if tan_abs < 1e-12 else (cfg.airspeed_mps ** 2) / (GRAVITY_MPS2 * tan_abs)
    return TurnResult(
        bank_angle_rad=bank_angle_rad,
        turn_radius_m=turn_radius_m,
        load_factor_g=load_factor_g,
        stall_speed_multiplier=stall_speed_multiplier,
    )
