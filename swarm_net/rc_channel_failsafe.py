"""RC transmitter PWM channel failsafe detector and neutral-stick fallback."""

from __future__ import annotations

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class RcFailsafeConfig:
    """Configuration for RC PWM failsafe detection."""

    pwm_min_us: float = 1000.0
    pwm_max_us: float = 2000.0
    failsafe_throttle_us: float = 950.0
    timeout_sec: float = 1.0


@dataclass(frozen=True)
class RcFailsafeOutput:
    """Output state of the RC channel failsafe detector."""

    in_failsafe: bool
    reason: str | None
    throttle_norm: float
    roll_norm: float
    pitch_norm: float
    yaw_norm: float


def validate_config(cfg: RcFailsafeConfig) -> None:
    """Validate configuration bounds and raise ValueError on invalid values."""
    vals = (cfg.pwm_min_us, cfg.pwm_max_us, cfg.failsafe_throttle_us, cfg.timeout_sec)
    if not all(math.isfinite(v) for v in vals):
        raise ValueError("config values must be finite")
    if cfg.pwm_min_us >= cfg.pwm_max_us:
        raise ValueError("pwm_min_us must be less than pwm_max_us")
    if cfg.timeout_sec <= 0.0:
        raise ValueError("timeout_sec must be positive")


def normalize_pwm(pwm_us: float, cfg: RcFailsafeConfig) -> float:
    """Normalize a PWM pulse width into [-1.0, 1.0] clamped to [pwm_min_us, pwm_max_us]."""
    if not math.isfinite(pwm_us):
        raise ValueError("pwm_us must be finite")
    clamped = max(cfg.pwm_min_us, min(cfg.pwm_max_us, pwm_us))
    return 2.0 * ((clamped - cfg.pwm_min_us) / (cfg.pwm_max_us - cfg.pwm_min_us)) - 1.0


def evaluate_rc_failsafe(
    cfg: RcFailsafeConfig,
    throttle_us: float,
    roll_us: float,
    pitch_us: float,
    yaw_us: float,
    dt_since_last_sec: float,
) -> RcFailsafeOutput:
    """Evaluate RC PWM channels and elapsed time since last valid frame."""
    validate_config(cfg)
    inputs = (throttle_us, roll_us, pitch_us, yaw_us, dt_since_last_sec)
    if not all(math.isfinite(v) for v in inputs) or dt_since_last_sec < 0.0:
        raise ValueError("channel inputs and dt_since_last_sec must be finite and non-negative")
    if dt_since_last_sec >= cfg.timeout_sec:
        return RcFailsafeOutput(True, "signal_timeout", -1.0, 0.0, 0.0, 0.0)
    if throttle_us < cfg.failsafe_throttle_us:
        return RcFailsafeOutput(True, "throttle_failsafe", -1.0, 0.0, 0.0, 0.0)
    return RcFailsafeOutput(
        False,
        None,
        normalize_pwm(throttle_us, cfg),
        normalize_pwm(roll_us, cfg),
        normalize_pwm(pitch_us, cfg),
        normalize_pwm(yaw_us, cfg),
    )
