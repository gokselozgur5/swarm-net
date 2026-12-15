"""Vertical TCAS resolution advisory solver for manned-aircraft intruders."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math


class TcasAdvisory(str, Enum):
    CLEAR = "clear"
    TRAFFIC_ADVISORY = "traffic_advisory"
    CLIMB = "climb"
    DESCEND = "descend"
    LEVEL_OFF = "level_off"


@dataclass(frozen=True)
class TcasConfig:
    tau_ta_s: float = 35.0
    tau_ra_s: float = 20.0
    dmod_m: float = 150.0
    zthr_m: float = 100.0


def modified_tau_s(range_m: float, range_rate_mps: float, dmod_m: float) -> float:
    """Compute modified horizontal tau in seconds for a closing intruder."""
    if not math.isfinite(range_m):
        raise ValueError("range_m must be finite")
    if not math.isfinite(dmod_m):
        raise ValueError("dmod_m must be finite")
    if math.isnan(range_rate_mps):
        raise ValueError("range_rate_mps must be finite")
    if range_rate_mps == float("-inf"):
        raise ValueError("range_rate_mps must be finite")
    if -1e-6 <= range_rate_mps < 0.0:
        raise ValueError("closing rate must exceed 1e-6")
    if range_rate_mps >= -1e-6:
        return math.inf
    return max(0.0, range_m - dmod_m) / (-range_rate_mps)


def solve_tcas_advisory(
    range_m: float,
    range_rate_mps: float,
    own_alt_m: float,
    own_vz_mps: float,
    intruder_alt_m: float,
    intruder_vz_mps: float,
    config: TcasConfig = TcasConfig(),
) -> TcasAdvisory:
    """Solve for the vertical TCAS resolution advisory."""
    vals = (range_m, range_rate_mps, own_alt_m, own_vz_mps, intruder_alt_m, intruder_vz_mps)
    if not all(math.isfinite(v) for v in vals) or range_m < 0.0:
        return TcasAdvisory.CLEAR
    tau = modified_tau_s(range_m, range_rate_mps, config.dmod_m)
    if not math.isfinite(config.tau_ta_s):
        raise ValueError("tau_ta_s must be finite")
    if not math.isfinite(config.dmod_m):
        raise ValueError("dmod_m must be finite")
    if not math.isfinite(config.tau_ra_s):
        raise ValueError("tau_ra_s must be finite")
    if not math.isfinite(config.zthr_m):
        raise ValueError("zthr_m must be finite")
    if tau > config.tau_ta_s and range_m > config.dmod_m:
        return TcasAdvisory.CLEAR
    if tau > config.tau_ra_s and range_m > config.dmod_m:
        return TcasAdvisory.TRAFFIC_ADVISORY
    dz = own_alt_m - intruder_alt_m
    proj_dz = dz + (own_vz_mps - intruder_vz_mps) * min(tau, config.tau_ra_s)
    if abs(dz) >= config.zthr_m and abs(proj_dz) >= config.zthr_m and dz * proj_dz > 0.0:
        return TcasAdvisory.LEVEL_OFF
    return TcasAdvisory.CLIMB if proj_dz >= 0.0 else TcasAdvisory.DESCEND
