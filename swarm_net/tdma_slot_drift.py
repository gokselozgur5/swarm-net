"""TDMA guard-band clock-drift margin calculator and adjacent-slot collision detector."""

from __future__ import annotations

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class TdmaSlotDriftConfig:
    """Configuration for TDMA slot timing and clock drift bounds."""

    slot_duration_ms: float
    guard_band_ms: float
    max_drift_ppm: float
    sync_interval_s: float

    def validate(self) -> None:
        """Ensure all timing parameters are finite and strictly positive."""
        vals = (
            self.slot_duration_ms,
            self.guard_band_ms,
            self.max_drift_ppm,
            self.sync_interval_s,
        )
        if any(not math.isfinite(v) or v <= 0.0 for v in vals):
            raise ValueError("all TDMA timing parameters must be finite and positive")


@dataclass(frozen=True)
class TdmaSlotDriftReport:
    """Evaluation result for TDMA guard-band margin and slot collision risk."""

    worst_case_drift_ms: float
    remaining_margin_ms: float
    collides: bool


def evaluate_slot_drift(config: TdmaSlotDriftConfig) -> TdmaSlotDriftReport:
    """Compute worst-case relative clock drift across a sync interval and detect collision."""
    config.validate()
    sync_ms = config.sync_interval_s * 1_000.0
    worst_case_drift_ms = 2.0 * (config.max_drift_ppm * 1e-6) * sync_ms
    remaining_margin_ms = config.guard_band_ms - worst_case_drift_ms
    collides = remaining_margin_ms <= 0.0 or worst_case_drift_ms >= config.slot_duration_ms
    return TdmaSlotDriftReport(
        worst_case_drift_ms=worst_case_drift_ms,
        remaining_margin_ms=remaining_margin_ms,
        collides=collides,
    )
