from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from enum import Enum
import math
from typing import Sequence


class JamSeverity(str, Enum):
    CLEAR = "clear"
    SUSPECT = "suspect"
    JAMMED = "jammed"
    CRITICAL = "critical"


@dataclass(frozen=True)
class GnssCn0Config:
    window_size: int = 16
    cn0_drop_warn_db: float = 6.0
    cn0_drop_crit_db: float = 12.0
    agc_drop_warn_db: float = 4.0
    min_sats: int = 4

    def validate(self) -> None:
        if self.window_size <= 0 or self.min_sats <= 0:
            raise ValueError("window_size and min_sats must be positive")
        vals = (self.cn0_drop_warn_db, self.cn0_drop_crit_db, self.agc_drop_warn_db)
        if not all(math.isfinite(v) and v > 0.0 for v in vals) or self.cn0_drop_crit_db < self.cn0_drop_warn_db:
            raise ValueError("invalid threshold configuration")


@dataclass(frozen=True)
class GnssCn0Report:
    baseline_cn0_db_hz: float
    baseline_agc_db: float
    cn0_drop_db: float
    agc_drop_db: float
    severity: JamSeverity


class GnssCn0JamDetector:
    def __init__(self, config: GnssCn0Config | None = None) -> None:
        self.config = config or GnssCn0Config()
        self.config.validate()
        self._cn0_window: deque[float] = deque(maxlen=self.config.window_size)
        self._agc_window: deque[float] = deque(maxlen=self.config.window_size)

    def evaluate(self, sats_cn0: Sequence[float], agc_db: float) -> GnssCn0Report:
        if not sats_cn0 or not math.isfinite(agc_db) or not all(math.isfinite(v) for v in sats_cn0):
            raise ValueError("invalid satellite C/N0 or AGC reading")
        mean_cn0 = sum(sats_cn0) / len(sats_cn0)
        if min(sats_cn0) == max(sats_cn0):
            mean_cn0 = min(sats_cn0)
        base_cn0 = sum(self._cn0_window) / len(self._cn0_window) if self._cn0_window else mean_cn0
        if self._cn0_window and min(self._cn0_window) == max(self._cn0_window):
            base_cn0 = min(self._cn0_window)
        base_agc = sum(self._agc_window) / len(self._agc_window) if self._agc_window else agc_db
        if self._agc_window and min(self._agc_window) == max(self._agc_window):
            base_agc = min(self._agc_window)
        cn0_drop = max(0.0, base_cn0 - mean_cn0)
        agc_drop = max(0.0, base_agc - agc_db)
        severity = self._classify(cn0_drop, agc_drop, len(sats_cn0))
        if severity is JamSeverity.CLEAR or not self._cn0_window:
            self._cn0_window.append(mean_cn0)
            self._agc_window.append(agc_db)
        return GnssCn0Report(base_cn0, base_agc, cn0_drop, agc_drop, severity)

    def _classify(self, cn0_drop: float, agc_drop: float, sat_count: int) -> JamSeverity:
        if cn0_drop >= self.config.cn0_drop_crit_db and agc_drop >= self.config.agc_drop_warn_db:
            return JamSeverity.CRITICAL
        if cn0_drop >= self.config.cn0_drop_warn_db and agc_drop >= self.config.agc_drop_warn_db:
            return JamSeverity.JAMMED
        if cn0_drop >= self.config.cn0_drop_warn_db or sat_count < self.config.min_sats:
            return JamSeverity.SUSPECT
        return JamSeverity.CLEAR
