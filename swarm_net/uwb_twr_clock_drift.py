"""Double-sided two-way ranging (DS-TWR) UWB clock-drift compensated estimator."""

from dataclasses import dataclass
import math
from typing import Optional

SPEED_OF_LIGHT_MPS: float = 299_792_458.0


@dataclass(frozen=True)
class UwbTwrConfig:
    """Configuration for DS-TWR UWB ranging."""

    speed_of_light_mps: float = SPEED_OF_LIGHT_MPS


@dataclass(frozen=True)
class DsTwrDelays:
    """Four-timestamp DS-TWR delay measurements in seconds."""

    t_round1_s: float
    t_reply1_s: float
    t_round2_s: float
    t_reply2_s: float


def is_valid_delays(delays: DsTwrDelays) -> bool:
    """Validate that all delays are finite, non-negative, and sum > 0."""
    vals = (delays.t_round1_s, delays.t_reply1_s, delays.t_round2_s, delays.t_reply2_s)
    if any(not math.isfinite(v) or v < 0.0 for v in vals):
        return False
    return sum(vals) > 0.0


def estimate_tof_s(delays: DsTwrDelays) -> Optional[float]:
    """Compute clock-drift compensated time-of-flight in seconds."""
    if not is_valid_delays(delays):
        return None
    num = delays.t_round1_s * delays.t_round2_s - delays.t_reply1_s * delays.t_reply2_s
    den = delays.t_round1_s + delays.t_round2_s + delays.t_reply1_s + delays.t_reply2_s
    tof = num / den
    return tof if math.isfinite(tof) and tof >= 0.0 else None


def estimate_distance_m(
    delays: DsTwrDelays, config: UwbTwrConfig = UwbTwrConfig()
) -> Optional[float]:
    """Estimate range distance in meters from DS-TWR delays."""
    if not math.isfinite(config.speed_of_light_mps) or config.speed_of_light_mps <= 0.0:
        return None
    tof = estimate_tof_s(delays)
    return None if tof is None else tof * config.speed_of_light_mps
