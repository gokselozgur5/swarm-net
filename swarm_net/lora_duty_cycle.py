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


def validate_modem_params(params: LoRaModemParams) -> None:
    """Validate Semtech LoRa SF7-SF12 modulation and framing bounds."""
    if isinstance(params.sf, bool) or not isinstance(params.sf, int) or not (7 <= params.sf <= 12):
        raise ValueError("sf must be an integer in [7, 12]")
    if not (math.isfinite(params.bandwidth_hz) and params.bandwidth_hz > 0.0):
        raise ValueError("bandwidth_hz must be finite and positive")
    if isinstance(params.coding_rate, bool) or not (1 <= params.coding_rate <= 4):
        raise ValueError("coding_rate must be an integer in [1, 4]")
    if isinstance(params.preamble_symbols, bool) or not math.isfinite(params.preamble_symbols) or params.preamble_symbols < 6:
        raise ValueError("preamble_symbols must be at least 6")
    if isinstance(params.payload_bytes, bool) or params.payload_bytes < 0:
        raise ValueError("payload_bytes must be non-negative")


def validate_duty_config(cfg: DutyCycleConfig) -> None:
    """Validate duty-cycle limit, sliding window, and packet guard bounds."""
    if not (math.isfinite(cfg.duty_cycle_limit) and 0.0 < cfg.duty_cycle_limit <= 1.0):
        raise ValueError("duty_cycle_limit must be finite in (0.0, 1.0]")
    if not (math.isfinite(cfg.window_s) and cfg.window_s > 0.0):
        raise ValueError("window_s must be finite and positive")
    if not (math.isfinite(cfg.min_gap_s) and cfg.min_gap_s >= 0.0):
        raise ValueError("min_gap_s must be finite and non-negative")
    if isinstance(cfg.max_payload_bytes, bool) or cfg.max_payload_bytes < 1:
        raise ValueError("max_payload_bytes must be a positive integer")
    if cfg.max_tx_airtime_s is not None and not (
        math.isfinite(cfg.max_tx_airtime_s) and cfg.max_tx_airtime_s > 0.0
    ):
        raise ValueError("max_tx_airtime_s must be finite and positive")


def compute_airtime(params: LoRaModemParams) -> AirtimeBreakdown:
    """Compute Semtech SX127x/SX126x Time-on-Air breakdown for SF7-SF12."""
    validate_modem_params(params)
    symbol_duration_s = float(1 << params.sf) / float(params.bandwidth_hz)
    if params.low_data_rate_optimize is None:
        ldro = symbol_duration_s >= 0.016
    else:
        ldro = bool(params.low_data_rate_optimize)
    de = 1 if ldro else 0
    ih = 0 if params.explicit_header else 1
    crc = 1 if params.crc_enabled else 0
    numerator = 8 * params.payload_bytes - 4 * params.sf + 28 + 16 * crc - 20 * ih
    denom = 4 * (params.sf - 2 * de)
    raw_blocks = math.ceil(numerator / denom)
    if raw_blocks < 0:
        raise ValueError("payload symbol blocks must be at least 0")
    payload_blocks = max(raw_blocks, 0)
    payload_symbols = 8 + payload_blocks * (params.coding_rate + 4)
    preamble_duration_s = (params.preamble_symbols + 4.25) * symbol_duration_s
    payload_duration_s = payload_symbols * symbol_duration_s
    return AirtimeBreakdown(
        symbol_duration_s=symbol_duration_s,
        preamble_duration_s=preamble_duration_s,
        payload_symbols=payload_symbols,
        payload_duration_s=payload_duration_s,
        total_airtime_s=preamble_duration_s + payload_duration_s,
        low_data_rate_optimized=ldro,
    )


def compute_time_on_air_s(params: LoRaModemParams) -> float:
    """Return total Semtech Time-on-Air duration in seconds."""
    return compute_airtime(params).total_airtime_s


def record_window_overlap_s(record: TxRecord, win_start_s: float, win_end_s: float) -> float:
    """Return airtime overlap between a TX record and [win_start_s, win_end_s]."""
    if not math.isfinite(record.timestamp_s) or not math.isfinite(record.airtime_s):
        raise ValueError("timestamp_s and airtime_s must be finite")
    if not math.isfinite(win_start_s):
        raise ValueError("win_start_s must be finite")
    if not math.isfinite(win_end_s):
        raise ValueError("win_end_s must be finite")
    start = max(record.timestamp_s, win_start_s)
    end = min(record.end_s, win_end_s)
    if record.timestamp_s >= win_start_s and record.end_s <= win_end_s:
        return record.airtime_s
    return max(0.0, end - start)


def window_used_airtime_s(records: Sequence[TxRecord], now_s: float, window_s: float) -> float:
    """Compute total airtime within sliding window [now_s - window_s, now_s]."""
    for rec in records:
        if not math.isfinite(rec.timestamp_s) or not math.isfinite(rec.airtime_s):
            raise ValueError("timestamp_s and airtime_s must be finite")
    if not math.isfinite(now_s):
        raise ValueError("now_s must be finite")
    if not math.isfinite(window_s):
        raise ValueError("window_s must be finite")
    win_start_s = now_s - window_s
    overlaps = [record_window_overlap_s(rec, win_start_s, now_s) for rec in records]
    if not overlaps:
        return 0.0
    total = sum(overlaps)
    if min(overlaps) == max(overlaps):
        total = min(overlaps) * len(overlaps)
    return total


def prune_expired_records(records: Sequence[TxRecord], now_s: float, window_s: float) -> List[TxRecord]:
    """Keep only TX records that still overlap or follow the sliding window."""
    if not math.isfinite(now_s):
        raise ValueError("now_s must be finite")
    if not math.isfinite(window_s):
        raise ValueError("window_s must be finite")
    cutoff_s = now_s - window_s
    kept: List[TxRecord] = []
    for rec in records:
        if not math.isfinite(rec.timestamp_s) or not math.isfinite(rec.airtime_s):
            raise ValueError("timestamp_s and airtime_s must be finite")
        if rec.end_s > cutoff_s:
            kept.append(rec)
    return kept


def latest_tx_end_s(records: Sequence[TxRecord]) -> Optional[float]:
    """Return the latest TX completion timestamp, or None when empty."""
    if not records:
        return None
    for rec in records:
        if not math.isfinite(rec.timestamp_s) or not math.isfinite(rec.airtime_s):
            raise ValueError("timestamp_s and airtime_s must be finite")
    return max(rec.end_s for rec in records)


def estimate_next_available_s(
    records: Sequence[TxRecord],
    now_s: float,
    airtime_s: float,
    cfg: DutyCycleConfig,
    last_tx_end_s: Optional[float] = None,
) -> float:
    """Estimate earliest timestamp >= now_s where transmission fits duty-cycle bounds."""
    validate_duty_config(cfg)
    if not (math.isfinite(now_s) and now_s >= 0.0):
        raise ValueError("now_s must be finite and non-negative")
    if not (math.isfinite(airtime_s) and airtime_s > 0.0):
        raise ValueError("airtime_s must be finite and positive")
    budget_s = cfg.duty_cycle_limit * cfg.window_s
    if budget_s < airtime_s <= budget_s + 1e-12:
        raise ValueError("airtime must not exceed the duty budget")
    if airtime_s > budget_s + 1e-12:
        return math.inf
    if cfg.max_tx_airtime_s is not None and airtime_s > cfg.max_tx_airtime_s + 1e-12:
        return math.inf
    last_end = latest_tx_end_s(records)
    if last_tx_end_s is not None:
        if not math.isfinite(last_tx_end_s):
            raise ValueError("last_tx_end_s must be finite")
        last_end = last_tx_end_s if last_end is None else max(last_end, last_tx_end_s)
    t_prev = max(now_s, last_end + cfg.min_gap_s) if last_end is not None else now_s
    target_used = max(0.0, budget_s - airtime_s)
    u_prev = window_used_airtime_s(records, t_prev, cfg.window_s)
    if target_used < u_prev <= target_used + 1e-12:
        raise ValueError("window airtime must not exceed the duty target")
    if u_prev <= target_used + 1e-12:
        return t_prev
    breakpoints = sorted(
        {
            pt
            for rec in records
            for pt in (rec.timestamp_s + cfg.window_s, rec.end_s + cfg.window_s)
            if pt > t_prev
        }
    )
    for t_next in breakpoints:
        u_next = window_used_airtime_s(records, t_next, cfg.window_s)
        if u_next <= target_used + 1e-12:
            du = u_prev - u_next
            if du <= 0.0:
                return t_next
            frac = min(1.0, max(0.0, (u_prev - target_used) / du))
            return t_prev + frac * (t_next - t_prev)
        t_prev, u_prev = t_next, u_next
    return t_prev


class LoRaDutyCycleRegulator:
    """Sliding-window LoRa sub-GHz duty-cycle regulator and slot estimator."""

    def __init__(self, config: Optional[DutyCycleConfig] = None) -> None:
        self.config = config or DutyCycleConfig()
        validate_duty_config(self.config)
        self._records: List[TxRecord] = []
        self._last_now_s: Optional[float] = None
        self._last_tx_end_s: Optional[float] = None

    def _advance_clock(self, now_s: float) -> None:
        if not (math.isfinite(now_s) and now_s >= 0.0):
            raise ValueError("now_s must be finite and non-negative")
        if self._last_now_s is not None and now_s < self._last_now_s:
            raise ValueError("now_s must be monotonically non-decreasing")
        self._last_now_s = float(now_s)
        self._records = prune_expired_records(self._records, now_s, self.config.window_s)

    @property
    def records(self) -> tuple[TxRecord, ...]:
        """Return retained sliding-window transmission records."""
        return tuple(self._records)

    def status(self, now_s: float) -> DutyCycleStatus:
        """Return current duty-cycle utilization and budget snapshot."""
        self._advance_clock(now_s)
        budget_s = self.config.duty_cycle_limit * self.config.window_s
        used_s = window_used_airtime_s(self._records, now_s, self.config.window_s)
        last_end = latest_tx_end_s(self._records)
        active_until = last_end if (last_end is not None and last_end > now_s) else now_s
        return DutyCycleStatus(
            now_s=now_s,
            used_airtime_s=used_s,
            budget_s=budget_s,
            remaining_budget_s=max(0.0, budget_s - used_s),
            duty_cycle_fraction=used_s / self.config.window_s,
            active_tx_until_s=active_until,
            record_count=len(self._records),
        )

    def check_transmit(self, now_s: float, params: LoRaModemParams) -> TxDecision:
        """Evaluate transmit permission and next available slot without recording."""
        self._advance_clock(now_s)
        airtime_s = compute_time_on_air_s(params)
        budget_s = self.config.duty_cycle_limit * self.config.window_s
        used_s = window_used_airtime_s(self._records, now_s, self.config.window_s)
        remaining_s = max(0.0, budget_s - used_s)

        def deny(reason: DutyDenialReason, next_slot: float) -> TxDecision:
            wait = math.inf if math.isinf(next_slot) else max(0.0, next_slot - now_s)
            return TxDecision(False, airtime_s, wait, next_slot, remaining_s, reason)

        if params.payload_bytes > self.config.max_payload_bytes:
            return deny(DutyDenialReason.PAYLOAD_TOO_LARGE, math.inf)
        if (
            self.config.max_tx_airtime_s is not None
            and self.config.max_tx_airtime_s < airtime_s <= self.config.max_tx_airtime_s + 1e-12
        ):
            raise ValueError("airtime must not exceed the configured maximum")
        if self.config.max_tx_airtime_s is not None and airtime_s > self.config.max_tx_airtime_s + 1e-12:
            return deny(DutyDenialReason.AIRTIME_TOO_LONG, math.inf)
        next_slot = estimate_next_available_s(
            self._records, now_s, airtime_s, self.config, last_tx_end_s=self._last_tx_end_s
        )
        last_end = self._last_tx_end_s if self._last_tx_end_s is not None else latest_tx_end_s(self._records)
        if last_end is not None and last_end - 1e-12 <= now_s < last_end:
            raise ValueError("transmit time must be at or after the radio end")
        if last_end is not None and now_s < last_end - 1e-12:
            return deny(DutyDenialReason.RADIO_BUSY, next_slot)
        if last_end is not None and last_end + self.config.min_gap_s - 1e-12 <= now_s < last_end + self.config.min_gap_s:
            raise ValueError("transmit time must be at or after the minimum gap")
        if last_end is not None and now_s < last_end + self.config.min_gap_s - 1e-12:
            return deny(DutyDenialReason.MIN_GAP, next_slot)
        if budget_s < used_s + airtime_s <= budget_s + 1e-12:
            raise ValueError("used airtime must not exceed the duty budget")
        if used_s + airtime_s > budget_s + 1e-12:
            return deny(DutyDenialReason.BUDGET_EXHAUSTED, next_slot)
        return TxDecision(True, airtime_s, 0.0, now_s, remaining_s, DutyDenialReason.NONE)

    def try_transmit(self, now_s: float, params: LoRaModemParams) -> TxDecision:
        """Check transmit permission and record the airtime span when allowed."""
        decision = self.check_transmit(now_s, params)
        if decision.allowed:
            rec = TxRecord(now_s, decision.airtime_s, params.payload_bytes, params.sf)
            self._records.append(rec)
            self._last_tx_end_s = (
                rec.end_s if self._last_tx_end_s is None else max(self._last_tx_end_s, rec.end_s)
            )
        return decision
