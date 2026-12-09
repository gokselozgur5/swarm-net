"""Hysteresis and time-to-trigger (TTT) multi-relay RF link handover controller."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence


@dataclass(frozen=True)
class HandoverConfig:
    """Configuration for hysteresis and time-to-trigger handover."""

    hysteresis_db: float = 3.0
    ttt_s: float = 1.0
    min_rssi_dbm: float = -95.0

    def validate(self) -> None:
        """Validate configuration parameters against NaN, infinity, and negative values."""
        if not math.isfinite(self.hysteresis_db) or self.hysteresis_db < 0.0:
            raise ValueError("hysteresis_db must be finite and non-negative")
        if not math.isfinite(self.ttt_s) or self.ttt_s < 0.0:
            raise ValueError("ttt_s must be finite and non-negative")
        if not math.isfinite(self.min_rssi_dbm):
            raise ValueError("min_rssi_dbm must be finite")


@dataclass(frozen=True)
class HandoverDecision:
    """Result of a single handover evaluation step."""

    active_relay: int | None
    switched: bool
    pending_relay: int | None
    pending_elapsed_s: float


class RfLinkHandover:
    """Stateful multi-relay RF link handover controller."""

    def __init__(self, config: HandoverConfig | None = None) -> None:
        self.config = config or HandoverConfig()
        self.config.validate()
        self.active_relay: int | None = None
        self.pending_relay: int | None = None
        self.pending_elapsed_s: float = 0.0

    def reset(self) -> None:
        """Reset active and pending handover state."""
        self.active_relay = None
        self.pending_relay = None
        self.pending_elapsed_s = 0.0

    def update(self, rssi_dbm: Sequence[float], dt_s: float) -> HandoverDecision:
        """Evaluate relay RSSI measurements over dt_s seconds."""
        if not math.isfinite(dt_s) or dt_s < 0.0:
            raise ValueError("dt_s must be finite and non-negative")

        valid = [
            (idx, val)
            for idx, val in enumerate(rssi_dbm)
            if math.isfinite(val) and val >= self.config.min_rssi_dbm
        ]
        if not valid:
            self.reset()
            return self._decision(False)

        best_idx, best_rssi = max(valid, key=lambda item: item[1])
        if self.active_relay is None:
            self.active_relay = best_idx
            return self._decision(True)

        curr_idx = self.active_relay
        curr_rssi = (
            rssi_dbm[curr_idx]
            if 0 <= curr_idx < len(rssi_dbm) and math.isfinite(rssi_dbm[curr_idx])
            else None
        )
        trigger = (
            True
            if curr_rssi is None or curr_rssi < self.config.min_rssi_dbm
            else (best_idx != curr_idx and best_rssi > curr_rssi + self.config.hysteresis_db)
        )

        if not trigger:
            self.pending_relay = None
            self.pending_elapsed_s = 0.0
            return self._decision(False)

        if self.pending_relay == best_idx:
            self.pending_elapsed_s += dt_s
        else:
            self.pending_relay = best_idx
            self.pending_elapsed_s = dt_s

        if self.pending_elapsed_s >= self.config.ttt_s:
            self.active_relay = best_idx
            self.pending_relay = None
            self.pending_elapsed_s = 0.0
            return self._decision(True)

        return self._decision(False)

    def _decision(self, switched: bool) -> HandoverDecision:
        return HandoverDecision(
            active_relay=self.active_relay,
            switched=switched,
            pending_relay=self.pending_relay,
            pending_elapsed_s=self.pending_elapsed_s,
        )
