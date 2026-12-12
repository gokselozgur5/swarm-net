"""Adaptive 1G-gated complementary roll/pitch attitude filter."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class ComplementaryAttitudeConfig:
    """Configuration for the complementary attitude filter."""

    alpha: float = 0.98
    gravity: float = 9.80665
    accel_gate_g: float = 0.25


@dataclass(frozen=True)
class AttitudeState:
    """Roll and pitch angles in radians."""

    roll: float = 0.0
    pitch: float = 0.0


class ComplementaryAttitudeFilter:
    """First-order gyro and accelerometer complementary roll/pitch filter."""

    def __init__(self, config: ComplementaryAttitudeConfig | None = None) -> None:
        cfg = config or ComplementaryAttitudeConfig()
        if not math.isfinite(cfg.alpha) or not (0.0 <= cfg.alpha <= 1.0):
            raise ValueError("alpha must be finite and in [0.0, 1.0]")
        if not math.isfinite(cfg.gravity) or cfg.gravity <= 0.0:
            raise ValueError("gravity must be finite and > 0.0")
        if not math.isfinite(cfg.accel_gate_g) or cfg.accel_gate_g <= 0.0:
            raise ValueError("accel_gate_g must be finite and > 0.0")
        self._config = cfg
        self._state = AttitudeState()
        self._initialized = False

    @property
    def state(self) -> AttitudeState:
        return self._state

    def reset(self) -> None:
        self._state = AttitudeState()
        self._initialized = False

    def accel_trust(self, ax: float, ay: float, az: float) -> float:
        if not all(math.isfinite(v) for v in (ax, ay, az)):
            raise ValueError("accelerometer axes must be finite")
        norm_g = math.sqrt(ax * ax + ay * ay + az * az) / self._config.gravity
        dev_g = abs(norm_g - 1.0)
        return max(0.0, min(1.0, 1.0 - dev_g / self._config.accel_gate_g))

    def update(
        self, gx: float, gy: float, ax: float, ay: float, az: float, dt: float
    ) -> AttitudeState:
        if not math.isfinite(dt) or dt <= 0.0:
            raise ValueError("dt must be finite and > 0.0")
        if not all(math.isfinite(v) for v in (gx, gy, ax, ay, az)):
            raise ValueError("sensor inputs must be finite")
        acc_roll = math.atan2(ay, az)
        acc_pitch = math.atan2(-ax, math.sqrt(ay * ay + az * az))
        if not self._initialized:
            self._state = AttitudeState(roll=acc_roll, pitch=acc_pitch)
            self._initialized = True
            return self._state
        trust = self.accel_trust(ax, ay, az)
        eff_alpha = 1.0 - (1.0 - self._config.alpha) * trust
        gyro_roll = self._state.roll + gx * dt
        gyro_pitch = self._state.pitch + gy * dt
        self._state = AttitudeState(
            roll=eff_alpha * gyro_roll + (1.0 - eff_alpha) * acc_roll,
            pitch=eff_alpha * gyro_pitch + (1.0 - eff_alpha) * acc_pitch,
        )
        return self._state
