"""Piecewise-linear Throttle PID Attenuation (TPA) gain scaler."""

from dataclasses import dataclass
import math
import sys


@dataclass(frozen=True)
class TpaConfig:
    breakpoint: float = 0.65
    rate: float = 0.35
    apply_to_p: bool = False
    apply_to_i: bool = False


@dataclass(frozen=True)
class TpaScaledTerms:
    p: float
    i: float
    d: float
    multiplier: float


def validate_tpa_config(cfg: TpaConfig) -> None:
    if not math.isfinite(cfg.breakpoint) or not (0.0 <= cfg.breakpoint <= 1.0):
        raise ValueError(f"invalid TPA breakpoint: {cfg.breakpoint}")
    if not math.isfinite(cfg.rate) or not (0.0 <= cfg.rate <= 1.0):
        raise ValueError(f"invalid TPA rate: {cfg.rate}")


def tpa_multiplier(throttle: float, cfg: TpaConfig = TpaConfig()) -> float:
    validate_tpa_config(cfg)
    if not math.isfinite(throttle) or not (0.0 <= throttle <= 1.0):
        raise ValueError(f"invalid throttle: {throttle}")
    if throttle <= cfg.breakpoint or (1.0 - cfg.breakpoint) <= sys.float_info.epsilon:
        return 1.0
    ratio = (throttle - cfg.breakpoint) / (1.0 - cfg.breakpoint)
    return max(0.0, min(1.0, 1.0 - cfg.rate * ratio))


def apply_tpa(
    p: float, i: float, d: float, throttle: float, cfg: TpaConfig = TpaConfig()
) -> TpaScaledTerms:
    if not (math.isfinite(p) and math.isfinite(i) and math.isfinite(d)):
        raise ValueError("PID terms must be finite")
    mult = tpa_multiplier(throttle, cfg)
    return TpaScaledTerms(
        p=p * mult if cfg.apply_to_p else p,
        i=i * mult if cfg.apply_to_i else i,
        d=d * mult,
        multiplier=mult,
    )
