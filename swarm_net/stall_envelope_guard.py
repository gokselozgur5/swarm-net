"""Fixed-wing bank-angle load-factor stall speed calculator and envelope protector."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class StallEnvelopeConfig:
    """Configuration for fixed-wing stall envelope protection."""

    stall_speed_1g_mps: float = 12.0
    safety_factor: float = 1.25
    max_bank_rad: float = math.pi / 3.0


@dataclass(frozen=True)
class StallEnvelopeStatus:
    """Result of evaluating airspeed against the bank-angle stall envelope."""

    load_factor: float
    stall_speed_mps: float
    min_safe_airspeed_mps: float
    margin_mps: float
    in_envelope_violation: bool


def evaluate_stall_envelope(
    cfg: StallEnvelopeConfig,
    airspeed_mps: float,
    bank_rad: float,
) -> StallEnvelopeStatus:
    """Evaluate bank-angle load factor, accelerated stall speed, and airspeed margin."""
    vals = (cfg.stall_speed_1g_mps, cfg.safety_factor, cfg.max_bank_rad, airspeed_mps, bank_rad)
    if not all(math.isfinite(v) for v in vals):
        raise ValueError("All inputs and configuration values must be finite.")
    if cfg.stall_speed_1g_mps <= 0.0:
        raise ValueError("stall_speed_1g_mps must be positive.")
    if cfg.safety_factor < 1.0:
        raise ValueError("safety_factor must be >= 1.0.")
    if cfg.max_bank_rad < 0.0 or cfg.max_bank_rad >= math.pi / 2.0:
        raise ValueError("max_bank_rad must be in [0, pi/2).")
    if airspeed_mps < 0.0:
        raise ValueError("airspeed_mps must be non-negative.")
    if abs(bank_rad) > cfg.max_bank_rad:
        raise ValueError("bank_rad magnitude exceeds max_bank_rad.")
    load_factor = 1.0 / math.cos(bank_rad)
    stall_speed_mps = cfg.stall_speed_1g_mps * math.sqrt(load_factor)
    min_safe_airspeed_mps = cfg.safety_factor * stall_speed_mps
    margin_mps = airspeed_mps - min_safe_airspeed_mps
    return StallEnvelopeStatus(load_factor, stall_speed_mps, min_safe_airspeed_mps, margin_mps, margin_mps < 0.0)
