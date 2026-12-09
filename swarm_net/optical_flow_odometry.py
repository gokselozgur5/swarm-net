"""Gyro-compensated 2D optical flow odometry integrator."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class OpticalFlowSample:
    """Single optical flow and body-rate gyro measurement sample."""

    flow_x_rad_s: float
    flow_y_rad_s: float
    gyro_x_rad_s: float
    gyro_y_rad_s: float
    agl_m: float
    dt_s: float


@dataclass(frozen=True)
class OpticalFlowState:
    """2D ground-frame velocity and dead-reckoned position state."""

    vx_m_s: float = 0.0
    vy_m_s: float = 0.0
    pos_x_m: float = 0.0
    pos_y_m: float = 0.0


class OpticalFlowOdometry:
    """Integrates gyro-compensated optical flow into 2D velocity and position."""

    def __init__(self) -> None:
        self._state = OpticalFlowState()

    @property
    def state(self) -> OpticalFlowState:
        return self._state

    def reset(self) -> None:
        self._state = OpticalFlowState()

    def update(self, sample: OpticalFlowSample) -> OpticalFlowState:
        vals = (sample.flow_x_rad_s, sample.flow_y_rad_s, sample.gyro_x_rad_s, sample.gyro_y_rad_s, sample.agl_m, sample.dt_s)
        if any(not math.isfinite(v) for v in vals):
            raise ValueError("non-finite optical flow input")
        if sample.agl_m <= 0.0:
            raise ValueError("AGL altitude must be positive")
        if sample.dt_s <= 0.0:
            raise ValueError("dt must be positive")
        vx = (sample.flow_x_rad_s - sample.gyro_x_rad_s) * sample.agl_m
        vy = (sample.flow_y_rad_s - sample.gyro_y_rad_s) * sample.agl_m
        self._state = OpticalFlowState(vx, vy, self._state.pos_x_m + vx * sample.dt_s, self._state.pos_y_m + vy * sample.dt_s)
        return self._state
