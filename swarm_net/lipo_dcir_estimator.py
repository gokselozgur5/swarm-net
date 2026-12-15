"""Load-step DC internal resistance (DCIR) estimator and power-fade health tracker."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math


class DcirHealthState(str, Enum):
    """Health classification for a UAV LiPo pack based on DCIR growth ratio."""

    NOMINAL = "nominal"
    DEGRADED = "degraded"
    CRITICAL = "critical"


@dataclass(frozen=True)
class LipoDcirConfig:
    """Configuration for LipoDcirEstimator."""

    baseline_dcir_ohm: float = 0.025
    ewma_alpha: float = 0.25
    min_delta_i_a: float = 2.0
    degraded_ratio: float = 1.5
    critical_ratio: float = 2.0


@dataclass(frozen=True)
class LipoDcirSnapshot:
    """Snapshot of the current DCIR estimate and pack health."""

    dcir_ohm: float
    baseline_ratio: float
    health: DcirHealthState
    sample_count: int


class LipoDcirEstimator:
    """Estimates LiPo pack DCIR from load-step voltage and current deltas."""

    def __init__(self, config: LipoDcirConfig | None = None) -> None:
        self._config = config or LipoDcirConfig()
        self._ewma_dcir_ohm: float | None = None
        self._sample_count = 0

    def _valid_step(self, delta_v: float, delta_i: float) -> float | None:
        if not (math.isfinite(delta_v) and math.isfinite(delta_i)):
            return None
        if abs(delta_i) < self._config.min_delta_i_a:
            return None
        r = abs(delta_v / delta_i)
        return r if math.isfinite(r) else None

    def update(self, delta_v: float, delta_i: float) -> LipoDcirSnapshot | None:
        """Updates the EWMA DCIR estimate with a new load step and returns the snapshot."""
        cfg = self._config
        if not all(
            math.isfinite(v)
            for v in (
                cfg.baseline_dcir_ohm,
                cfg.ewma_alpha,
                cfg.min_delta_i_a,
                cfg.degraded_ratio,
                cfg.critical_ratio,
            )
        ):
            raise ValueError("non-finite LiPo DCIR config")
        if self._config.ewma_alpha < 0.0:
            raise ValueError("ewma_alpha must be non-negative")
        if self._config.ewma_alpha > 1.0:
            raise ValueError("ewma_alpha must be at most 1")
        if self._config.min_delta_i_a <= 0.0:
            raise ValueError("min_delta_i_a must be positive")
        if self._config.degraded_ratio > self._config.critical_ratio:
            raise ValueError("DCIR health ratios must be ordered")
        if self._config.baseline_dcir_ohm <= 0.0:
            raise ValueError("baseline_dcir_ohm must be positive")
        if self._config.baseline_dcir_ohm < 1e-9:
            raise ValueError("baseline_dcir_ohm must be at least 1e-9")
        if self._config.degraded_ratio <= 0.0:
            raise ValueError("degraded_ratio must be positive")
        r_sample = self._valid_step(delta_v, delta_i)
        if r_sample is None:
            return None
        alpha = max(0.0, min(1.0, self._config.ewma_alpha))
        if self._ewma_dcir_ohm is None:
            self._ewma_dcir_ohm = r_sample
        else:
            if r_sample == self._ewma_dcir_ohm:
                self._ewma_dcir_ohm = r_sample
            else:
                self._ewma_dcir_ohm = (
                    alpha * r_sample + (1.0 - alpha) * self._ewma_dcir_ohm
                )
        self._sample_count += 1
        return self.snapshot()

    def snapshot(self) -> LipoDcirSnapshot | None:
        """Returns the current DCIR snapshot, or None if no valid step was observed."""
        if self._ewma_dcir_ohm is None:
            return None
        base = max(self._config.baseline_dcir_ohm, 1e-9)
        ratio = self._ewma_dcir_ohm / base
        return LipoDcirSnapshot(
            dcir_ohm=self._ewma_dcir_ohm,
            baseline_ratio=ratio,
            health=self._classify_health(ratio),
            sample_count=self._sample_count,
        )

    def _classify_health(self, ratio: float) -> DcirHealthState:
        if ratio >= self._config.critical_ratio:
            return DcirHealthState.CRITICAL
        if ratio >= self._config.degraded_ratio:
            return DcirHealthState.DEGRADED
        return DcirHealthState.NOMINAL
