"""PID controller with back-calculation anti-windup and derivative-on-measurement."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class PidConfig:
    """Configuration parameters for BackcalcPidAwu."""

    kp: float
    ki: float
    kd: float
    kaw: float
    out_min: float
    out_max: float


class BackcalcPidAwu:
    """PID controller with back-calculation tracking anti-windup."""

    def __init__(self, cfg: PidConfig) -> None:
        vals = (cfg.kp, cfg.ki, cfg.kd, cfg.kaw, cfg.out_min, cfg.out_max)
        if not all(math.isfinite(v) for v in vals):
            raise ValueError("pid config values must be finite")
        if cfg.out_min >= cfg.out_max:
            raise ValueError("out_min must be strictly less than out_max")
        if cfg.kaw < 0.0:
            raise ValueError("kaw must be non-negative")
        self.cfg = cfg
        self.integral = 0.0
        self.prev_meas: float | None = None

    def reset(self) -> None:
        """Reset internal integrator and derivative measurement state."""
        self.integral = 0.0
        self.prev_meas = None

    def update(self, setpoint: float, meas: float, dt: float) -> float:
        """Compute saturated control output with back-calculation anti-windup."""
        if not (math.isfinite(setpoint) and math.isfinite(meas) and math.isfinite(dt)) or dt <= 0.0:
            raise ValueError("setpoint, meas must be finite and dt must be positive")
        err = setpoint - meas
        p_term = self.cfg.kp * err
        d_term = 0.0 if self.prev_meas is None else -self.cfg.kd * (meas - self.prev_meas) / dt
        self.prev_meas = meas

        i_cand = self.integral + self.cfg.ki * err * dt
        u_unsat = p_term + i_cand + d_term
        u_sat = max(self.cfg.out_min, min(self.cfg.out_max, u_unsat))
        self.integral = i_cand + self.cfg.kaw * (u_sat - u_unsat) * dt
        return u_sat
