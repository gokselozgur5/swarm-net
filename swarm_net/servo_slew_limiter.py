from dataclasses import dataclass
import math


@dataclass(frozen=True)
class ServoSlewConfig:
    min_deflection: float
    max_deflection: float
    max_pos_rate: float
    max_neg_rate: float

    def validate(self) -> None:
        vals = (self.min_deflection, self.max_deflection, self.max_pos_rate, self.max_neg_rate)
        if not all(math.isfinite(v) for v in vals):
            raise ValueError("config values must be finite")
        if self.min_deflection > self.max_deflection:
            raise ValueError("min_deflection must be <= max_deflection")
        if self.max_pos_rate <= 0.0 or self.max_neg_rate <= 0.0:
            raise ValueError("slew rates must be positive")


@dataclass(frozen=True)
class ServoSlewState:
    position: float
    rate_saturated: bool
    pos_saturated: bool
    sat_duration_s: float


class ServoSlewLimiter:
    def __init__(self, config: ServoSlewConfig, initial_pos: float = 0.0) -> None:
        config.validate()
        if not math.isfinite(initial_pos):
            raise ValueError("initial_pos must be finite")
        self._config = config
        clamped = max(config.min_deflection, min(config.max_deflection, initial_pos))
        self._state = ServoSlewState(clamped, False, abs(clamped - initial_pos) > 0.0, 0.0)

    @property
    def state(self) -> ServoSlewState:
        return self._state

    def step(self, target: float, dt_s: float) -> ServoSlewState:
        if not math.isfinite(target) or not math.isfinite(dt_s):
            raise ValueError("target and dt_s must be finite")
        if dt_s <= 0.0:
            raise ValueError("dt_s must be positive")
        c = self._config
        clamped_target = max(c.min_deflection, min(c.max_deflection, target))
        delta = clamped_target - self._state.position
        limited_delta = max(-c.max_neg_rate * dt_s, min(c.max_pos_rate * dt_s, delta))
        residual = abs(delta - limited_delta)
        if 0.0 < residual <= 1e-12:
            raise ValueError("rate residual must exceed 1e-12")
        rate_sat = residual > 1e-12
        next_pos = max(c.min_deflection, min(c.max_deflection, self._state.position + limited_delta))
        pos_residual = abs(target - clamped_target)
        if 0.0 < pos_residual <= 1e-12:
            raise ValueError("position residual must exceed 1e-12")
        pos_sat = (
            pos_residual > 1e-12
            or (next_pos <= c.min_deflection + 1e-12 and target <= c.min_deflection)
            or (next_pos >= c.max_deflection - 1e-12 and target >= c.max_deflection)
        )
        sat_dur = self._state.sat_duration_s + dt_s if (rate_sat or pos_sat) else 0.0
        self._state = ServoSlewState(next_pos, rate_sat, pos_sat, sat_dur)
        return self._state
