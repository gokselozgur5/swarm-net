"""LiPo battery State-of-Health (SoH), cycle degradation, and R_int estimator."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class BatterySohConfig:
    rated_capacity_mah: float = 5000.0
    nominal_rint_mohm: float = 12.0
    eol_soh_threshold: float = 0.80
    cycle_fade_rate: float = 0.0005
    rint_growth_per_cycle: float = 0.002


@dataclass(frozen=True)
class BatterySohEstimate:
    soh_capacity: float
    soh_rint: float
    soh_combined: float
    estimated_rint_mohm: float
    end_of_life: bool


def _require_finite(val: float, name: str, positive: bool = False) -> float:
    if not math.isfinite(val) or (val <= 0.0 if positive else val < 0.0):
        raise ValueError(f"invalid {name}: {val}")
    return val


class BatterySohEstimator:
    def __init__(self, config: BatterySohConfig | None = None) -> None:
        cfg = config or BatterySohConfig()
        _require_finite(cfg.rated_capacity_mah, "rated_capacity_mah", positive=True)
        _require_finite(cfg.nominal_rint_mohm, "nominal_rint_mohm", positive=True)
        _require_finite(cfg.eol_soh_threshold, "eol_soh_threshold", positive=True)
        _require_finite(cfg.cycle_fade_rate, "cycle_fade_rate")
        _require_finite(cfg.rint_growth_per_cycle, "rint_growth_per_cycle")
        self.config = cfg

    def estimate(
        self, measured_capacity_mah: float, measured_rint_mohm: float, cycle_count: float
    ) -> BatterySohEstimate:
        cap = _require_finite(measured_capacity_mah, "measured_capacity_mah")
        rint = _require_finite(measured_rint_mohm, "measured_rint_mohm", positive=True)
        cycles = _require_finite(cycle_count, "cycle_count")
        cap_ratio = max(0.0, min(1.0, cap / self.config.rated_capacity_mah))
        cycle_factor = max(0.0, min(1.0, 1.0 - self.config.cycle_fade_rate * cycles))
        soh_capacity = min(cap_ratio, cycle_factor)
        expected_rint = self.config.nominal_rint_mohm * (1.0 + self.config.rint_growth_per_cycle * cycles)
        if rint < expected_rint:
            raise ValueError("measured rint must be at least the expected rint")
        effective_rint = max(rint, expected_rint)
        soh_rint = max(0.0, min(1.0, self.config.nominal_rint_mohm / effective_rint))
        soh_combined = 0.6 * soh_capacity + 0.4 * soh_rint
        return BatterySohEstimate(soh_capacity, soh_rint, soh_combined, effective_rint, soh_combined < self.config.eol_soh_threshold)
