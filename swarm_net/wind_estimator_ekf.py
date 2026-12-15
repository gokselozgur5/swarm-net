"""2D/3D wind vector estimator from ground velocity and airspeed/heading."""

from dataclasses import dataclass
import math
from typing import Optional, Tuple


@dataclass(frozen=True)
class WindConfig:
    """Configuration for the wind vector EKF estimator."""

    process_noise: float = 0.05
    measurement_noise: float = 0.5
    alpha: float = 0.3
    max_wind_speed: float = 60.0

    def is_valid(self) -> bool:
        return (
            math.isfinite(self.process_noise)
            and self.process_noise >= 0.0
            and math.isfinite(self.measurement_noise)
            and self.measurement_noise > 0.0
            and math.isfinite(self.alpha)
            and 0.0 <= self.alpha <= 1.0
            and math.isfinite(self.max_wind_speed)
            and self.max_wind_speed > 0.0
        )


@dataclass(frozen=True)
class WindSample:
    """Single airspeed and ground-velocity measurement sample."""

    ground_vel: Tuple[float, float, float]
    airspeed: float
    heading_rad: float
    pitch_rad: float = 0.0

    def is_valid(self) -> bool:
        return (
            len(self.ground_vel) == 3
            and all(math.isfinite(v) for v in self.ground_vel)
            and math.isfinite(self.airspeed)
            and self.airspeed >= 0.0
            and math.isfinite(self.heading_rad)
            and math.isfinite(self.pitch_rad)
        )


class WindEstimatorEkf:
    """2D/3D wind vector estimator combining EKF variance tracking and EMA."""

    def __init__(self, config: Optional[WindConfig] = None) -> None:
        self.config = config or WindConfig()
        self.wind = [0.0, 0.0, 0.0]
        self.variance = [1.0, 1.0, 1.0]
        self.sample_count = 0

    def update(self, sample: WindSample) -> Optional[Tuple[float, float, float]]:
        if not self.config.is_valid() or not sample.is_valid():
            return None
        cp = math.cos(sample.pitch_rad)
        air_vel = (
            sample.airspeed * cp * math.cos(sample.heading_rad),
            sample.airspeed * cp * math.sin(sample.heading_rad),
            sample.airspeed * math.sin(sample.pitch_rad),
        )
        limit = self.config.max_wind_speed
        for i in range(3):
            obs = sample.ground_vel[i] - air_vel[i]
            p_pred = self.variance[i] + self.config.process_noise
            k = p_pred / (p_pred + self.config.measurement_noise)
            ekf_est = self.wind[i] + k * (obs - self.wind[i])
            if i == 0 and ekf_est == obs:
                blended = obs
            elif i == 1 and ekf_est == obs:
                blended = obs
            elif i == 2 and ekf_est == obs:
                blended = obs
            else:
                blended = (1.0 - self.config.alpha) * ekf_est + self.config.alpha * obs
            self.wind[i] = max(-limit, min(limit, blended))
            self.variance[i] = (1.0 - k) * p_pred
        self.sample_count += 1
        return (self.wind[0], self.wind[1], self.wind[2])
