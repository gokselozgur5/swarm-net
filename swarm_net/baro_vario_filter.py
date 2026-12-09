from dataclasses import dataclass
import math


@dataclass(frozen=True)
class BaroVarioConfig:
    kp: float = 2.0
    ki: float = 0.5
    min_dt: float = 1e-4

    def __post_init__(self) -> None:
        if not (math.isfinite(self.kp) and math.isfinite(self.ki) and math.isfinite(self.min_dt)):
            raise ValueError("config parameters must be finite")
        if self.kp <= 0.0 or self.ki < 0.0 or self.min_dt <= 0.0:
            raise ValueError("invalid config bounds")


@dataclass(frozen=True)
class BaroVarioState:
    altitude_m: float
    climb_rate_mps: float
    accel_bias_mps2: float


class BaroVarioFilter:
    def __init__(self, config: BaroVarioConfig | None = None) -> None:
        self.config = config or BaroVarioConfig()
        self._altitude_m = 0.0
        self._climb_rate_mps = 0.0
        self._accel_bias_mps2 = 0.0
        self._initialized = False

    def state(self) -> BaroVarioState:
        return BaroVarioState(self._altitude_m, self._climb_rate_mps, self._accel_bias_mps2)

    def reset(self) -> None:
        self._altitude_m = 0.0
        self._climb_rate_mps = 0.0
        self._accel_bias_mps2 = 0.0
        self._initialized = False

    def update(self, baro_alt_m: float, accel_z_mps2: float, dt_s: float) -> BaroVarioState:
        if not (math.isfinite(baro_alt_m) and math.isfinite(accel_z_mps2)):
            raise ValueError("sensor inputs must be finite")
        if not math.isfinite(dt_s) or dt_s < self.config.min_dt:
            raise ValueError("dt_s must be finite and >= min_dt")
        if not self._initialized:
            self._altitude_m = baro_alt_m
            self._climb_rate_mps = 0.0
            self._accel_bias_mps2 = 0.0
            self._initialized = True
            return self.state()
        err = baro_alt_m - self._altitude_m
        self._climb_rate_mps += (accel_z_mps2 - self._accel_bias_mps2 + self.config.ki * err) * dt_s
        self._altitude_m += (self._climb_rate_mps + self.config.kp * err) * dt_s
        return self.state()
