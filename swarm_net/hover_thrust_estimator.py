from dataclasses import dataclass
import math


@dataclass(frozen=True)
class HoverThrustConfig:
    initial_hover_thrust: float = 0.5
    min_hover_thrust: float = 0.1
    max_hover_thrust: float = 0.9
    process_noise: float = 1e-4
    measurement_noise: float = 0.05
    gravity_mps2: float = 9.80665


class HoverThrustEstimator:
    def __init__(self, config: HoverThrustConfig = HoverThrustConfig()) -> None:
        vals = (
            config.initial_hover_thrust,
            config.min_hover_thrust,
            config.max_hover_thrust,
            config.process_noise,
            config.measurement_noise,
            config.gravity_mps2,
        )
        if not all(math.isfinite(v) for v in vals):
            raise ValueError("HoverThrustConfig fields must be finite")
        if not (0.0 < config.min_hover_thrust < config.max_hover_thrust <= 1.0):
            raise ValueError("Invalid hover thrust bounds")
        if config.process_noise < 0.0 or config.measurement_noise <= 0.0 or config.gravity_mps2 <= 0.0:
            raise ValueError("Invalid noise or gravity configuration")
        self.config = config
        self.hover_thrust = min(max(config.initial_hover_thrust, config.min_hover_thrust), config.max_hover_thrust)
        self.variance = 0.05

    def update(self, thrust_cmd: float, accel_z_mps2: float) -> float:
        if not (math.isfinite(thrust_cmd) and math.isfinite(accel_z_mps2)):
            raise ValueError("Inputs must be finite")
        if not (0.0 < thrust_cmd <= 1.0):
            raise ValueError("thrust_cmd must be in (0.0, 1.0]")
        g = self.config.gravity_mps2
        h = self.hover_thrust
        innovation = accel_z_mps2 - g * (thrust_cmd / h - 1.0)
        jacobian = -g * thrust_cmd / (h * h)
        p_pred = self.variance + self.config.process_noise
        gain = (p_pred * jacobian) / (jacobian * p_pred * jacobian + self.config.measurement_noise)
        self.hover_thrust = min(max(h + gain * innovation, self.config.min_hover_thrust), self.config.max_hover_thrust)
        raw_variance = (1.0 - gain * jacobian) * p_pred
        if raw_variance < 1e-9:
            raise ValueError("variance must be at least 1e-9")
        self.variance = max(raw_variance, 1e-9)
        return self.hover_thrust
