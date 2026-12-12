from dataclasses import dataclass
import math
from typing import List

BIT_BATTERY = 1 << 0
BIT_GPS = 1 << 1
BIT_IMU = 1 << 2
BIT_THROTTLE = 1 << 3
BIT_TILT = 1 << 4


@dataclass(frozen=True)
class PrearmConfig:
    min_battery_v: float = 14.0
    min_gps_fix_type: int = 3
    max_hdop: float = 2.0
    max_rc_throttle: float = 0.05
    max_tilt_deg: float = 15.0

    def validate(self) -> None:
        if not math.isfinite(self.min_battery_v) or self.min_battery_v <= 0.0:
            raise ValueError("min_battery_v")
        if not math.isfinite(self.max_hdop) or self.max_hdop <= 0.0:
            raise ValueError("max_hdop")
        if not math.isfinite(self.max_rc_throttle) or not (0.0 <= self.max_rc_throttle <= 1.0):
            raise ValueError("max_rc_throttle")
        if not math.isfinite(self.max_tilt_deg) or not (0.0 <= self.max_tilt_deg <= 90.0):
            raise ValueError("max_tilt_deg")


@dataclass(frozen=True)
class PrearmTelemetry:
    battery_v: float
    gps_fix_type: int
    hdop: float
    imu_calibrated: bool
    rc_throttle: float
    tilt_deg: float


@dataclass(frozen=True)
class PrearmReport:
    passed: bool
    bitmask: int
    reasons: List[str]


def check_prearm(cfg: PrearmConfig, t: PrearmTelemetry) -> PrearmReport:
    cfg.validate()
    bitmask = 0
    reasons: List[str] = []
    if not math.isfinite(t.battery_v) or t.battery_v < cfg.min_battery_v:
        bitmask |= BIT_BATTERY
        reasons.append("battery_low")
    if (
        not math.isfinite(t.gps_fix_type)
        or t.gps_fix_type < cfg.min_gps_fix_type
        or not math.isfinite(t.hdop)
        or t.hdop > cfg.max_hdop
    ):
        bitmask |= BIT_GPS
        reasons.append("gps_unhealthy")
    if not t.imu_calibrated:
        bitmask |= BIT_IMU
        reasons.append("imu_uncalibrated")
    if not math.isfinite(t.rc_throttle) or t.rc_throttle < 0.0 or t.rc_throttle > cfg.max_rc_throttle:
        bitmask |= BIT_THROTTLE
        reasons.append("rc_throttle_not_low")
    if not math.isfinite(t.tilt_deg) or abs(t.tilt_deg) > cfg.max_tilt_deg:
        bitmask |= BIT_TILT
        reasons.append("tilt_exceeded")
    return PrearmReport(passed=(bitmask == 0), bitmask=bitmask, reasons=reasons)
