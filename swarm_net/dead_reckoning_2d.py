"""GPS-denied 2D dead-reckoning position integrator with uncertainty envelope."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class DeadReckoningConfig:
    initial_uncertainty_m: float
    drift_rate_mps: float


@dataclass(frozen=True)
class DeadReckoningState:
    x_m: float
    y_m: float
    uncertainty_m: float
    elapsed_s: float


class DeadReckoning2D:
    """Integrates airspeed, heading, and wind estimate over time."""

    def __init__(self, x_m: float, y_m: float, config: DeadReckoningConfig) -> None:
        if not (math.isfinite(x_m) and math.isfinite(y_m) and math.isfinite(config.initial_uncertainty_m)):
            raise ValueError("initial position and uncertainty must be finite")
        if not math.isfinite(config.drift_rate_mps) or config.drift_rate_mps < 0.0 or config.initial_uncertainty_m < 0.0:
            raise ValueError("drift_rate_mps and initial_uncertainty_m must be non-negative")
        self._config = config
        self._state = DeadReckoningState(x_m, y_m, config.initial_uncertainty_m, 0.0)

    @property
    def state(self) -> DeadReckoningState:
        return self._state

    def step(self, airspeed_mps: float, heading_rad: float, wind_x_mps: float, wind_y_mps: float, dt_s: float) -> DeadReckoningState:
        if not math.isfinite(dt_s) or dt_s <= 0.0:
            raise ValueError("dt_s must be finite and positive")
        if not all(math.isfinite(v) for v in (airspeed_mps, heading_rad, wind_x_mps, wind_y_mps)):
            raise ValueError("kinematic inputs must be finite")
        vx = airspeed_mps * math.cos(heading_rad) + wind_x_mps
        vy = airspeed_mps * math.sin(heading_rad) + wind_y_mps
        self._state = DeadReckoningState(
            x_m=self._state.x_m + vx * dt_s,
            y_m=self._state.y_m + vy * dt_s,
            uncertainty_m=self._state.uncertainty_m + self._config.drift_rate_mps * dt_s,
            elapsed_s=self._state.elapsed_s + dt_s,
        )
        return self._state

    def reset_fix(self, x_m: float, y_m: float, uncertainty_m: float) -> DeadReckoningState:
        if not (math.isfinite(x_m) and math.isfinite(y_m) and math.isfinite(uncertainty_m)) or uncertainty_m < 0.0:
            raise ValueError("fix position and non-negative uncertainty must be finite")
        self._state = DeadReckoningState(x_m, y_m, uncertainty_m, 0.0)
        return self._state
