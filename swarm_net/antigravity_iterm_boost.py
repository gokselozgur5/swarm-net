from dataclasses import dataclass
import math


@dataclass(frozen=True)
class AntiGravityConfig:
    gain: float = 5.0
    cutoff_hz: float = 15.0
    decay_hz: float = 3.0
    max_boost: float = 4.0
    threshold: float = 0.02


class AntiGravityBooster:
    def __init__(self, config: AntiGravityConfig | None = None) -> None:
        cfg = config or AntiGravityConfig()
        if (
            not math.isfinite(cfg.gain) or cfg.gain < 0.0
            or not math.isfinite(cfg.cutoff_hz) or cfg.cutoff_hz <= 0.0
            or not math.isfinite(cfg.decay_hz) or cfg.decay_hz <= 0.0
            or not math.isfinite(cfg.max_boost) or cfg.max_boost < 1.0
            or not math.isfinite(cfg.threshold) or cfg.threshold < 0.0
        ):
            raise ValueError("Invalid AntiGravityConfig")
        self.config = cfg
        self._prev_throttle: float | None = None
        self._hp_state = 0.0
        self._boost_factor = 1.0

    def reset(self) -> None:
        self._prev_throttle = None
        self._hp_state = 0.0
        self._boost_factor = 1.0

    @property
    def current_boost(self) -> float:
        return self._boost_factor

    def update(self, throttle: float, dt_s: float) -> float:
        if not math.isfinite(throttle) or not math.isfinite(dt_s) or dt_s <= 0.0:
            raise ValueError("Invalid throttle or dt_s")
        if self._prev_throttle is None:
            self._prev_throttle = throttle
            return self._boost_factor
        rc = 1.0 / (2.0 * math.pi * self.config.cutoff_hz)
        alpha = rc / (rc + dt_s)
        hp = alpha * (self._hp_state + throttle - self._prev_throttle)
        self._hp_state = hp
        self._prev_throttle = throttle

        rate = abs(hp) / dt_s
        excess = max(0.0, rate - self.config.threshold)
        target = min(1.0 + self.config.gain * excess, self.config.max_boost)
        if target >= self._boost_factor:
            self._boost_factor = target
        else:
            decay = math.exp(-2.0 * math.pi * self.config.decay_hz * dt_s)
            self._boost_factor = target + (self._boost_factor - target) * decay
        return self._boost_factor
