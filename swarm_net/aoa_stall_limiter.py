"""Angle-of-attack stall margin tracker and pitch-down envelope limiter."""

from dataclasses import dataclass
from enum import Enum
import math


class StallLevel(str, Enum):
    NORMAL = "normal"
    WARNING = "warning"
    CRITICAL = "critical"


@dataclass(frozen=True)
class AoaConfig:
    warn_aoa_deg: float
    crit_aoa_deg: float
    max_pitch_up_deg: float
    pitch_down_override_deg: float


@dataclass(frozen=True)
class AoaLimiterOutput:
    aoa_deg: float
    stall_margin_deg: float
    level: StallLevel
    clamped_pitch_deg: float


def validate_config(cfg: AoaConfig) -> None:
    vals = (cfg.warn_aoa_deg, cfg.crit_aoa_deg, cfg.max_pitch_up_deg, cfg.pitch_down_override_deg)
    if any(not math.isfinite(v) for v in vals):
        raise ValueError("non-finite config value")
    if cfg.warn_aoa_deg >= cfg.crit_aoa_deg or cfg.pitch_down_override_deg > cfg.max_pitch_up_deg:
        raise ValueError("invalid AoA thresholds")


def estimate_aoa_deg(vx_mps: float, vz_mps: float) -> float:
    if not math.isfinite(vx_mps) or not math.isfinite(vz_mps):
        raise ValueError("non-finite airspeed")
    if vx_mps <= 0.0:
        raise ValueError("forward airspeed must be positive")
    return math.degrees(math.atan2(vz_mps, vx_mps))


def evaluate_aoa_limiter(aoa_deg: float, pitch_cmd_deg: float, cfg: AoaConfig) -> AoaLimiterOutput:
    validate_config(cfg)
    if not math.isfinite(aoa_deg) or not math.isfinite(pitch_cmd_deg):
        raise ValueError("non-finite input")
    margin = cfg.crit_aoa_deg - aoa_deg
    if aoa_deg >= cfg.crit_aoa_deg:
        level, max_allowed = StallLevel.CRITICAL, cfg.pitch_down_override_deg
    elif aoa_deg >= cfg.warn_aoa_deg:
        level, max_allowed = StallLevel.WARNING, cfg.max_pitch_up_deg * 0.5
    else:
        level, max_allowed = StallLevel.NORMAL, cfg.max_pitch_up_deg
    return AoaLimiterOutput(aoa_deg, margin, level, min(pitch_cmd_deg, max_allowed))
