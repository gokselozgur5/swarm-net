"""LoRa sub-GHz duty-cycle and Semtech Time-on-Air regulator."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math
from typing import List, Optional, Sequence


class DutyDenialReason(str, Enum):
    """Deterministic denial reason for LoRa transmit gate."""

    NONE = "none"
    RADIO_BUSY = "radio_busy"
    MIN_GAP = "min_gap"
    BUDGET_EXHAUSTED = "budget_exhausted"
    PAYLOAD_TOO_LARGE = "payload_too_large"
    AIRTIME_TOO_LONG = "airtime_too_long"


@dataclass(frozen=True)
class LoRaModemParams:
    """Semtech LoRa PHY framing and modulation parameters."""

    sf: int = 7
    bandwidth_hz: float = 125_000.0
    coding_rate: int = 1
    preamble_symbols: int = 8
    payload_bytes: int = 16
    explicit_header: bool = True
    crc_enabled: bool = True
    low_data_rate_optimize: Optional[bool] = None


@dataclass(frozen=True)
class AirtimeBreakdown:
    """Detailed Semtech Time-on-Air symbol and duration breakdown."""

    symbol_duration_s: float
    preamble_duration_s: float
    payload_symbols: int
    payload_duration_s: float
    total_airtime_s: float
    low_data_rate_optimized: bool


@dataclass(frozen=True)
class DutyCycleConfig:
    """Sliding-window duty-cycle budget and packet guard bounds."""

    duty_cycle_limit: float = 0.01
    window_s: float = 3600.0
    min_gap_s: float = 0.0
    max_payload_bytes: int = 255
    max_tx_airtime_s: Optional[float] = None


@dataclass(frozen=True)
class TxRecord:
    """Completed or active LoRa packet transmission span."""

    timestamp_s: float
    airtime_s: float
    payload_bytes: int
    sf: int

    @property
    def end_s(self) -> float:
        return self.timestamp_s + self.airtime_s


@dataclass(frozen=True)
class TxDecision:
    """Transmit permission decision and next-available-slot estimate."""

    allowed: bool
    airtime_s: float
    wait_s: float
    next_available_s: float
    remaining_budget_s: float
    reason: DutyDenialReason


@dataclass(frozen=True)
class DutyCycleStatus:
    """Sliding-window duty-cycle utilization snapshot."""

    now_s: float
    used_airtime_s: float
    budget_s: float
    remaining_budget_s: float
    duty_cycle_fraction: float
    active_tx_until_s: float
    record_count: int
