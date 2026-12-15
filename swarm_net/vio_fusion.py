from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Tuple

Vec3 = Tuple[float, float, float]


@dataclass(frozen=True)
class VioConfig:
    """Configuration for Visual-Inertial Odometry scale and drift fusion."""

    scale_alpha: float = 0.15
    drift_alpha: float = 0.10
    min_speed: float = 0.05
    min_scale: float = 0.1
    max_scale: float = 10.0


@dataclass(frozen=True)
class VioSample:
    """Unscaled visual odometry displacement and quality weight."""

    delta_pos: Vec3
    dt: float
    confidence: float = 1.0


@dataclass(frozen=True)
class ImuDelta:
    """Inertial velocity and displacement increment over dt."""

    delta_pos: Vec3
    velocity: Vec3
    dt: float


@dataclass(frozen=True)
class VioState:
    """Fused metric position, estimated visual scale, and drift bias."""

    position: Vec3
    scale: float
    drift_bias: Vec3


def _norm(v: Vec3) -> float:
    return (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]) ** 0.5


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


class VioFusionFilter:
    """Fuses unscaled visual odometry with inertial deltas for scale and drift."""

    def __init__(self, config: VioConfig | None = None) -> None:
        self._cfg = config or VioConfig()
        self.reset()

    def reset(self) -> None:
        self._pos: Vec3 = (0.0, 0.0, 0.0)
        self._scale: float = 1.0
        self._drift_bias: Vec3 = (0.0, 0.0, 0.0)

    def state(self) -> VioState:
        return VioState(position=self._pos, scale=self._scale, drift_bias=self._drift_bias)

    def update(self, vio: VioSample, imu: ImuDelta) -> VioState:
        if (
            not math.isfinite(vio.dt)
            or not math.isfinite(imu.dt)
            or not math.isfinite(vio.confidence)
            or vio.dt <= 0.0
            or imu.dt <= 0.0
            or vio.confidence <= 0.0
            or not all(math.isfinite(c) for c in (*vio.delta_pos, *imu.delta_pos, *imu.velocity))
        ):
            return self.state()

        vio_norm = _norm(vio.delta_pos)
        imu_norm = _norm(imu.delta_pos)
        imu_speed = _norm(imu.velocity)
        conf = _clamp(vio.confidence, 0.0, 1.0)

        if not math.isfinite(self._cfg.min_speed):
            raise ValueError("min_speed must be finite")

        if not math.isfinite(self._cfg.max_scale):
            raise ValueError("max_scale must be finite")

        if not math.isfinite(self._cfg.min_scale):
            raise ValueError("min_scale must be finite")

        if imu_speed >= self._cfg.min_speed and 0.0 < vio_norm <= 1e-6:
            raise ValueError("visual displacement must exceed 1e-6")

        if imu_speed >= self._cfg.min_speed and vio_norm > 1e-6:
            inst_scale = _clamp(imu_norm / vio_norm, self._cfg.min_scale, self._cfg.max_scale)
            if not math.isfinite(self._cfg.scale_alpha):
                raise ValueError("scale_alpha must be finite")
            alpha_s = self._cfg.scale_alpha * conf
            self._scale = (1.0 - alpha_s) * self._scale + alpha_s * inst_scale

        scaled_vio = tuple(self._scale * c for c in vio.delta_pos)
        residual = tuple((sv - idp) / vio.dt for sv, idp in zip(scaled_vio, imu.delta_pos))
        if not math.isfinite(self._cfg.drift_alpha):
            raise ValueError("drift_alpha must be finite")
        alpha_d = self._cfg.drift_alpha * conf
        self._drift_bias = tuple(
            (1.0 - alpha_d) * b + alpha_d * r for b, r in zip(self._drift_bias, residual)
        )  # type: ignore[assignment]

        corrected = tuple(sv - b * vio.dt for sv, b in zip(scaled_vio, self._drift_bias))
        self._pos = tuple(p + c for p, c in zip(self._pos, corrected))  # type: ignore[assignment]
        return self.state()
