from dataclasses import dataclass
from enum import Enum
import math


class CrashReason(str, Enum):
    NONE = "none"
    HIGH_G_JERK = "high_g_jerk"
    GYRO_SATURATION = "gyro_saturation"
    SUSTAINED_INVERSION = "sustained_inversion"


@dataclass(frozen=True)
class CrashConfig:
    accel_jerk_threshold_g_s: float = 200.0
    gyro_sat_rad_s: float = 25.0
    inversion_cos_threshold: float = -0.5
    inversion_hold_s: float = 0.3


class CrashImpactDetector:
    def __init__(self, config: CrashConfig | None = None) -> None:
        cfg = config or CrashConfig()
        if (
            not _pos(cfg.accel_jerk_threshold_g_s)
            or not _pos(cfg.gyro_sat_rad_s)
            or not _pos(cfg.inversion_hold_s)
            or not (math.isfinite(cfg.inversion_cos_threshold) and -1.0 <= cfg.inversion_cos_threshold <= 1.0)
        ):
            raise ValueError("invalid crash detector config")
        self._cfg = cfg
        self._prev_accel: tuple[float, float, float] | None = None
        self._inv_elapsed_s = 0.0
        self.disarm_latched = False
        self.reason = CrashReason.NONE

    def reset(self) -> None:
        self._prev_accel = None
        self._inv_elapsed_s = 0.0
        self.disarm_latched = False
        self.reason = CrashReason.NONE

    def update(self, accel_g: tuple[float, float, float], gyro_rad_s: tuple[float, float, float], body_z_world_z: float, dt_s: float) -> bool:
        if not _pos(dt_s) or not math.isfinite(body_z_world_z) or any(not math.isfinite(v) for v in (*accel_g, *gyro_rad_s)):
            raise ValueError("invalid telemetry sample")
        if self.disarm_latched:
            return True
        jerk = 0.0 if self._prev_accel is None else math.sqrt(sum((a - b) ** 2 for a, b in zip(accel_g, self._prev_accel))) / dt_s
        self._prev_accel = accel_g
        gyro_mag = math.sqrt(sum(g * g for g in gyro_rad_s))
        if jerk >= self._cfg.accel_jerk_threshold_g_s:
            self._latch(CrashReason.HIGH_G_JERK)
        elif gyro_mag >= self._cfg.gyro_sat_rad_s:
            self._latch(CrashReason.GYRO_SATURATION)
        elif body_z_world_z <= self._cfg.inversion_cos_threshold:
            self._inv_elapsed_s += dt_s
            if self._inv_elapsed_s >= self._cfg.inversion_hold_s:
                self._latch(CrashReason.SUSTAINED_INVERSION)
        else:
            self._inv_elapsed_s = 0.0
        return self.disarm_latched

    def _latch(self, reason: CrashReason) -> None:
        self.disarm_latched = True
        self.reason = reason


def _pos(value: float) -> bool:
    return math.isfinite(value) and value > 0.0
