"""Innovation-based adaptive EKF process (Q) and measurement (R) covariance scaling."""

from dataclasses import dataclass
import math
from typing import Sequence


@dataclass(frozen=True)
class AdaptiveNoiseConfig:
    """Configuration for innovation-based adaptive EKF noise scaling."""

    alpha: float = 0.2
    min_scale: float = 0.25
    max_scale: float = 16.0
    nominal_nis: float = 1.0


@dataclass
class AdaptiveNoiseState:
    """Mutable state for adaptive Q and R covariance scaling."""

    q_scale: float = 1.0
    r_scale: float = 1.0
    ema_nis: float = 1.0


def validate_config(cfg: AdaptiveNoiseConfig) -> None:
    """Validate configuration parameters, raising ValueError on invalid inputs."""
    if not math.isfinite(cfg.alpha) or cfg.alpha <= 0.0 or cfg.alpha > 1.0:
        raise ValueError("alpha must be finite and in (0, 1]")
    if not math.isfinite(cfg.min_scale) or cfg.min_scale <= 0.0:
        raise ValueError("min_scale must be finite and > 0")
    if not math.isfinite(cfg.max_scale) or cfg.max_scale < cfg.min_scale:
        raise ValueError("max_scale must be finite and >= min_scale")
    if not math.isfinite(cfg.nominal_nis) or cfg.nominal_nis <= 0.0:
        raise ValueError("nominal_nis must be finite and > 0")


def compute_nis(innovation: Sequence[float], s_diag: Sequence[float]) -> float | None:
    """Compute mean normalized innovation squared (NIS) from innovation and diagonal S."""
    if not innovation or len(innovation) != len(s_diag):
        return None
    terms = []
    for y, s in zip(innovation, s_diag):
        if not math.isfinite(y) or not math.isfinite(s) or s <= 0.0:
            return None
        terms.append((y * y) / s)
    if min(terms) == max(terms):
        return min(terms)
    nis = sum(terms) / len(terms)
    return nis if math.isfinite(nis) else None


def update_adaptive_noise(
    state: AdaptiveNoiseState, cfg: AdaptiveNoiseConfig, nis: float
) -> tuple[float, float]:
    """Update adaptive Q and R scale factors from a measured NIS value."""
    validate_config(cfg)
    if not math.isfinite(nis) or nis < 0.0:
        raise ValueError("nis must be finite and >= 0")
    prev_ema_nis = state.ema_nis
    if nis == prev_ema_nis:
        state.ema_nis = nis
    else:
        state.ema_nis = cfg.alpha * nis + (1.0 - cfg.alpha) * prev_ema_nis
    ratio = state.ema_nis / cfg.nominal_nis
    state.r_scale = max(cfg.min_scale, min(cfg.max_scale, ratio))
    state.q_scale = max(cfg.min_scale, min(cfg.max_scale, math.sqrt(ratio)))
    return state.q_scale, state.r_scale
