"""3-axis PID controller with integral anti-windup."""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass
class PIDGains:
    """PID tuning gains and output/integral limits."""

    kp: float = 1.0
    ki: float = 0.0
    kd: float = 0.0
    integral_limit: float = 10.0
    output_limit: float | None = None

    def __post_init__(self) -> None:
        if not math.isfinite(self.kp):
            raise ValueError("kp must be finite")
        if not math.isfinite(self.ki):
            raise ValueError("ki must be finite")
        if not math.isfinite(self.kd):
            raise ValueError("kd must be finite")
        if not math.isfinite(self.integral_limit) or self.integral_limit < 0.0:
            raise ValueError("integral_limit must be finite and non-negative")
        if self.output_limit is not None and (
            not math.isfinite(self.output_limit) or self.output_limit < 0.0
        ):
            raise ValueError("output_limit must be finite and non-negative")


class AxisPID:
    """Single-axis PID controller with anti-windup clamping."""

    def __init__(self, gains: PIDGains) -> None:
        self.gains = gains
        self._integral = 0.0
        self._prev_error: float | None = None

    def reset(self) -> None:
        """Reset integral accumulator and previous error."""
        self._integral = 0.0
        self._prev_error = None

    def update(self, setpoint: float, measurement: float, dt: float) -> float:
        """Compute PID control output for a single timestep."""
        if not math.isfinite(dt) or dt <= 0.0:
            raise ValueError("dt must be finite and positive")
        if not math.isfinite(setpoint) or not math.isfinite(measurement):
            raise ValueError("setpoint and measurement must be finite")
        error = setpoint - measurement
        self._integral = max(
            -self.gains.integral_limit,
            min(self.gains.integral_limit, self._integral + error * dt),
        )
        derivative = 0.0 if self._prev_error is None else (error - self._prev_error) / dt
        self._prev_error = error
        output = (
            self.gains.kp * error
            + self.gains.ki * self._integral
            + self.gains.kd * derivative
        )
        if self.gains.output_limit is not None:
            limit = self.gains.output_limit
            output = max(-limit, min(limit, output))
        return output


class PID3Axis:
    """3-axis (x, y, z) PID controller."""

    def __init__(
        self,
        x_gains: PIDGains | None = None,
        y_gains: PIDGains | None = None,
        z_gains: PIDGains | None = None,
    ) -> None:
        self.axes = (
            AxisPID(x_gains or PIDGains()),
            AxisPID(y_gains or PIDGains()),
            AxisPID(z_gains or PIDGains()),
        )

    def reset(self) -> None:
        """Reset all three axis controllers."""
        for axis in self.axes:
            axis.reset()

    def update(
        self,
        setpoint: tuple[float, float, float],
        measurement: tuple[float, float, float],
        dt: float,
    ) -> tuple[float, float, float]:
        """Compute 3-axis PID control output."""
        return (
            self.axes[0].update(setpoint[0], measurement[0], dt),
            self.axes[1].update(setpoint[1], measurement[1], dt),
            self.axes[2].update(setpoint[2], measurement[2], dt),
        )
