"""UWB first-path vs total-received-power NLOS range-bias classifier."""

from dataclasses import dataclass
from enum import Enum
import math


class NlosClass(str, Enum):
    LOS = "los"
    UNCERTAIN = "uncertain"
    NLOS = "nlos"


@dataclass(frozen=True)
class NlosConfig:
    los_delta_db: float = 6.0
    nlos_delta_db: float = 12.0
    max_bias_m: float = 1.5
    nlos_var_scale: float = 9.0
    base_var_m2: float = 0.04

    def validate(self) -> None:
        vals = (self.los_delta_db, self.nlos_delta_db, self.max_bias_m, self.nlos_var_scale, self.base_var_m2)
        if not all(math.isfinite(v) for v in vals):
            raise ValueError("config contains non-finite value")
        if self.los_delta_db < 0.0 or self.nlos_delta_db <= self.los_delta_db:
            raise ValueError("invalid delta thresholds")
        if self.max_bias_m < 0.0 or self.nlos_var_scale < 1.0 or self.base_var_m2 <= 0.0:
            raise ValueError("invalid bias or variance parameters")


@dataclass(frozen=True)
class NlosEstimate:
    nlos_class: NlosClass
    nlos_prob: float
    corrected_range_m: float
    variance_m2: float


def classify_uwb_nlos(
    raw_range_m: float,
    rx_power_dbm: float,
    fp_power_dbm: float,
    cfg: NlosConfig | None = None,
) -> NlosEstimate:
    cfg = cfg or NlosConfig()
    cfg.validate()
    if not all(math.isfinite(v) for v in (raw_range_m, rx_power_dbm, fp_power_dbm)):
        raise ValueError("reading contains non-finite value")
    if raw_range_m < 0.0:
        raise ValueError("raw_range_m must be non-negative")

    delta_db = max(0.0, rx_power_dbm - fp_power_dbm)
    prob = min(1.0, max(0.0, (delta_db - cfg.los_delta_db) / (cfg.nlos_delta_db - cfg.los_delta_db)))
    nlos_class = NlosClass.LOS if delta_db <= cfg.los_delta_db else (NlosClass.NLOS if delta_db >= cfg.nlos_delta_db else NlosClass.UNCERTAIN)
    corrected = max(0.0, raw_range_m - prob * cfg.max_bias_m)
    variance = cfg.base_var_m2 * (1.0 + prob * (cfg.nlos_var_scale - 1.0))
    return NlosEstimate(nlos_class=nlos_class, nlos_prob=prob, corrected_range_m=corrected, variance_m2=variance)
