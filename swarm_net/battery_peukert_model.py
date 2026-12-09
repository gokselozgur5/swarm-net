"""Peukert effective battery capacity and remaining flight runtime estimator."""

from dataclasses import dataclass
import math


def _validate_positive_finite(value: float, name: str) -> float:
    if not math.isfinite(value) or value <= 0.0:
        raise ValueError(f"{name} must be finite and > 0")
    return float(value)


@dataclass(frozen=True)
class PeukertEstimate:
    """Estimated effective capacity and remaining runtime at a given load current."""

    effective_capacity_ah: float
    remaining_hours: float
    remaining_seconds: float


@dataclass(frozen=True)
class PeukertBatteryConfig:
    """Configuration parameters for a Peukert battery discharge model."""

    nominal_capacity_ah: float
    rated_hours: float
    peukert_exponent: float

    def __post_init__(self) -> None:
        _validate_positive_finite(self.nominal_capacity_ah, "nominal_capacity_ah")
        _validate_positive_finite(self.rated_hours, "rated_hours")
        if not math.isfinite(self.peukert_exponent) or self.peukert_exponent < 1.0:
            raise ValueError("peukert_exponent must be finite and >= 1.0")

    def effective_capacity_ah(self, current_draw_a: float) -> float:
        """Return effective capacity in ampere-hours under current_draw_a."""
        current = _validate_positive_finite(current_draw_a, "current_draw_a")
        rated_current_a = self.nominal_capacity_ah / self.rated_hours
        return self.nominal_capacity_ah * (rated_current_a / current) ** (self.peukert_exponent - 1.0)

    def estimate_runtime(self, current_draw_a: float, soc: float) -> PeukertEstimate:
        """Estimate effective capacity and remaining runtime for soc in [0.0, 1.0]."""
        if not math.isfinite(soc) or not 0.0 <= soc <= 1.0:
            raise ValueError("soc must be finite and within [0.0, 1.0]")
        eff_cap = self.effective_capacity_ah(current_draw_a)
        remaining_hours = (eff_cap / current_draw_a) * soc
        return PeukertEstimate(
            effective_capacity_ah=eff_cap,
            remaining_hours=remaining_hours,
            remaining_seconds=remaining_hours * 3600.0,
        )
