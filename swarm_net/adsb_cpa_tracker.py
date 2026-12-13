"""3D ADS-B intruder closest-point-of-approach (CPA) tracker and traffic alert classifier."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math
from typing import Sequence


class TrafficAlertSeverity(str, Enum):
    CLEAR = "clear"
    TRAFFIC_ADVISORY = "traffic_advisory"
    RESOLUTION_ADVISORY = "resolution_advisory"


@dataclass(frozen=True)
class CpaConfig:
    ta_horizontal_m: float = 1500.0
    ta_vertical_m: float = 300.0
    ra_horizontal_m: float = 500.0
    ra_vertical_m: float = 150.0
    lookahead_s: float = 60.0


@dataclass(frozen=True)
class CpaResult:
    time_to_cpa_s: float
    horizontal_miss_m: float
    vertical_miss_m: float
    severity: TrafficAlertSeverity


def _validate_vec3(vec: Sequence[float], name: str) -> None:
    if len(vec) != 3 or not all(math.isfinite(v) for v in vec):
        raise ValueError(f"{name} must be a 3-element finite vector")


def validate_config(cfg: CpaConfig) -> None:
    vals = (
        cfg.ta_horizontal_m,
        cfg.ta_vertical_m,
        cfg.ra_horizontal_m,
        cfg.ra_vertical_m,
        cfg.lookahead_s,
    )
    if not all(math.isfinite(v) and v > 0.0 for v in vals):
        raise ValueError("All CPA thresholds and lookahead_s must be finite and > 0")


def evaluate_cpa(
    own_pos: Sequence[float],
    own_vel: Sequence[float],
    intruder_pos: Sequence[float],
    intruder_vel: Sequence[float],
    cfg: CpaConfig = CpaConfig(),
) -> CpaResult:
    """Compute 3D CPA time, horizontal/vertical miss distance, and alert severity."""
    _validate_vec3(own_pos, "own_pos")
    _validate_vec3(own_vel, "own_vel")
    _validate_vec3(intruder_pos, "intruder_pos")
    _validate_vec3(intruder_vel, "intruder_vel")
    validate_config(cfg)

    dp = [intruder_pos[i] - own_pos[i] for i in range(3)]
    dv = [intruder_vel[i] - own_vel[i] for i in range(3)]
    dv_sq = sum(v * v for v in dv)
    if 0.0 < dv_sq <= 1e-12:
        raise ValueError("relative speed squared must exceed 1e-12")
    raw_t = -sum(dp[i] * dv[i] for i in range(3)) / dv_sq if dv_sq > 1e-12 else 0.0
    t_cpa = max(0.0, min(cfg.lookahead_s, raw_t))

    rx = dp[0] + dv[0] * t_cpa
    ry = dp[1] + dv[1] * t_cpa
    rz = dp[2] + dv[2] * t_cpa
    h_miss = math.hypot(rx, ry)
    v_miss = abs(rz)

    if h_miss <= cfg.ra_horizontal_m and v_miss <= cfg.ra_vertical_m:
        severity = TrafficAlertSeverity.RESOLUTION_ADVISORY
    elif h_miss <= cfg.ta_horizontal_m and v_miss <= cfg.ta_vertical_m:
        severity = TrafficAlertSeverity.TRAFFIC_ADVISORY
    else:
        severity = TrafficAlertSeverity.CLEAR

    return CpaResult(
        time_to_cpa_s=t_cpa,
        horizontal_miss_m=h_miss,
        vertical_miss_m=v_miss,
        severity=severity,
    )
