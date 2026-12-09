from dataclasses import dataclass
import math


@dataclass(frozen=True)
class DtermBoostConfig:
    d_min: float
    d_max: float
    setpoint_thresh: float
    gyro_thresh: float
    smoothing_alpha: float


class DtermDynamicBoost:
    """Dynamic D-min PID derivative gain booster with low-pass smoothing."""

    def __init__(self, config: DtermBoostConfig) -> None:
        vals = (
            config.d_min,
            config.d_max,
            config.setpoint_thresh,
            config.gyro_thresh,
            config.smoothing_alpha,
        )
        if any(not math.isfinite(v) for v in vals):
            raise ValueError("DtermBoostConfig fields must be finite")
        if (
            config.d_min < 0.0
            or config.d_max < config.d_min
            or config.setpoint_thresh <= 0.0
            or config.gyro_thresh <= 0.0
            or config.smoothing_alpha <= 0.0
            or config.smoothing_alpha > 1.0
        ):
            raise ValueError("Invalid DtermBoostConfig bounds")
        self.config = config
        self.current_gain = config.d_min

    def reset(self) -> None:
        self.current_gain = self.config.d_min

    def update(self, setpoint_rate: float, gyro_rate: float) -> float:
        if not math.isfinite(setpoint_rate) or not math.isfinite(gyro_rate):
            raise ValueError("setpoint_rate and gyro_rate must be finite")
        sp_activity = min(max(abs(setpoint_rate) / self.config.setpoint_thresh, 0.0), 1.0)
        gyro_activity = min(max(abs(gyro_rate) / self.config.gyro_thresh, 0.0), 1.0)
        activity = max(sp_activity, gyro_activity)
        target_gain = self.config.d_min + activity * (self.config.d_max - self.config.d_min)
        self.current_gain += self.config.smoothing_alpha * (target_gain - self.current_gain)
        return self.current_gain
