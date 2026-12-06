"""LiPo thermal runaway early warning and emergency land guard."""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass
from enum import Enum
import math


class RunawaySeverity(str, Enum):
    """Thermal runaway risk severity levels."""

    NOMINAL = "nominal"
    ADVISORY = "advisory"
    WARNING = "warning"
    EMERGENCY_LAND = "emergency_land"


class LandGuardAction(str, Enum):
    """Flight safety action recommended by the thermal runaway guard."""

    CONTINUE = "continue"
    REDUCE_LOAD = "reduce_load"
    RETURN_TO_HOME = "return_to_home"
    EMERGENCY_LAND = "emergency_land"


@dataclass(frozen=True)
class ThermalRunawayConfig:
    """Validated thresholds for LiPo cell imbalance and thermal runaway detection."""

    warn_temp_c: float = 55.0
    critical_temp_c: float = 70.0
    runaway_temp_c: float = 85.0
    warn_slope_c_per_s: float = 0.25
    critical_slope_c_per_s: float = 0.60
    imbalance_warn_v: float = 0.12
    imbalance_critical_v: float = 0.25
    min_cell_critical_v: float = 3.10
    ema_alpha: float = 0.40
    latch_confirm_steps: int = 2


def validate_thermal_runaway_config(cfg: ThermalRunawayConfig) -> None:
    """Validate temperature, dT/dt slope, cell voltage, and filter parameters."""
    vals = (
        cfg.warn_temp_c, cfg.critical_temp_c, cfg.runaway_temp_c,
        cfg.warn_slope_c_per_s, cfg.critical_slope_c_per_s,
        cfg.imbalance_warn_v, cfg.imbalance_critical_v,
        cfg.min_cell_critical_v, cfg.ema_alpha,
    )
    if not all(math.isfinite(v) for v in vals):
        raise ValueError("all numeric configuration values must be finite")
    if not (cfg.warn_temp_c < cfg.critical_temp_c < cfg.runaway_temp_c):
        raise ValueError("temperatures must satisfy warn < critical < runaway")
    if not (0.0 < cfg.warn_slope_c_per_s < cfg.critical_slope_c_per_s):
        raise ValueError("slopes must satisfy 0 < warn_slope < critical_slope")
    if not (0.0 < cfg.imbalance_warn_v < cfg.imbalance_critical_v):
        raise ValueError("imbalance thresholds must satisfy 0 < warn < critical")
    if not (0.0 < cfg.min_cell_critical_v < 4.5) or not (0.0 < cfg.ema_alpha <= 1.0):
        raise ValueError("min_cell_critical_v in (0, 4.5) and ema_alpha in (0, 1] required")
    if cfg.latch_confirm_steps < 1:
        raise ValueError("latch_confirm_steps must be >= 1")


@dataclass(frozen=True)
class ThermalSample:
    """Timestamped LiPo pack thermal and per-cell voltage telemetry sample."""

    timestamp_s: float
    pack_temp_c: float
    cell_voltages_v: tuple[float, ...]
    current_a: float = 0.0


@dataclass(frozen=True)
class CellImbalanceReport:
    """Per-cell LiPo voltage spread and under-voltage diagnostic summary."""

    min_cell_v: float
    max_cell_v: float
    mean_cell_v: float
    delta_v: float
    weakest_cell_index: int
    imbalance_warn: bool
    imbalance_critical: bool
    under_voltage: bool


def analyze_cell_imbalance(
    cell_voltages_v: Sequence[float],
    cfg: ThermalRunawayConfig = ThermalRunawayConfig(),
) -> CellImbalanceReport:
    """Analyze LiPo cell voltage spread, weakest cell, and under-voltage state."""
    validate_thermal_runaway_config(cfg)
    if not cell_voltages_v:
        raise ValueError("cell_voltages_v must contain at least one cell")
    if any(not math.isfinite(v) or v <= 0.0 for v in cell_voltages_v):
        raise ValueError("cell voltages must be finite and positive")
    min_idx = min(range(len(cell_voltages_v)), key=cell_voltages_v.__getitem__)
    min_v = cell_voltages_v[min_idx]
    max_v = max(cell_voltages_v)
    mean_v = sum(cell_voltages_v) / len(cell_voltages_v)
    delta_v = max_v - min_v
    return CellImbalanceReport(
        min_cell_v=min_v,
        max_cell_v=max_v,
        mean_cell_v=mean_v,
        delta_v=delta_v,
        weakest_cell_index=min_idx,
        imbalance_warn=delta_v >= cfg.imbalance_warn_v,
        imbalance_critical=delta_v >= cfg.imbalance_critical_v,
        under_voltage=min_v <= cfg.min_cell_critical_v,
    )


@dataclass(frozen=True)
class ThermalSlopeEstimate:
    """Instantaneous and smoothed dT/dt thermal slope estimate."""

    dt_s: float
    d_temp_c: float
    slope_c_per_s: float
    ema_slope_c_per_s: float
    slope_warn: bool
    slope_critical: bool


def compute_thermal_slope(
    prev_temp_c: float,
    curr_temp_c: float,
    dt_s: float,
    prev_ema_slope: float | None = None,
    cfg: ThermalRunawayConfig = ThermalRunawayConfig(),
) -> ThermalSlopeEstimate:
    """Compute instantaneous and EMA-smoothed dT/dt thermal slope in C/s."""
    validate_thermal_runaway_config(cfg)
    if prev_ema_slope is not None and not math.isfinite(prev_ema_slope):
        raise ValueError("prev_ema_slope must be finite")
    if not (math.isfinite(prev_temp_c) and math.isfinite(curr_temp_c) and math.isfinite(dt_s)):
        raise ValueError("temperatures and dt_s must be finite")
    if dt_s <= 0.0:
        raise ValueError("dt_s must be positive")
    d_temp = curr_temp_c - prev_temp_c
    slope = d_temp / dt_s
    ema = slope if prev_ema_slope is None else cfg.ema_alpha * slope + (1.0 - cfg.ema_alpha) * prev_ema_slope
    return ThermalSlopeEstimate(
        dt_s=dt_s,
        d_temp_c=d_temp,
        slope_c_per_s=slope,
        ema_slope_c_per_s=ema,
        slope_warn=ema >= cfg.warn_slope_c_per_s,
        slope_critical=ema >= cfg.critical_slope_c_per_s,
    )


def estimate_time_to_runaway_s(
    temp_c: float, slope_c_per_s: float, runaway_temp_c: float
) -> float | None:
    """Estimate seconds remaining until runaway_temp_c at the current positive slope."""
    if not math.isfinite(temp_c):
        raise ValueError("temp_c must be finite")
    if not math.isfinite(slope_c_per_s):
        raise ValueError("slope_c_per_s must be finite")
    if not math.isfinite(runaway_temp_c):
        raise ValueError("runaway_temp_c must be finite")
    if temp_c >= runaway_temp_c:
        return 0.0
    if slope_c_per_s <= 1e-6:
        return None
    return (runaway_temp_c - temp_c) / slope_c_per_s


@dataclass(frozen=True)
class RunawayAssessment:
    """Composite thermal runaway risk assessment and landing guard output."""

    severity: RunawaySeverity
    action: LandGuardAction
    reasons: tuple[str, ...]
    pack_temp_c: float
    slope_c_per_s: float
    cell_delta_v: float
    min_cell_v: float
    time_to_runaway_s: float | None
    emergency_land_latched: bool


def _collect_reasons(temp_c: float, slope: ThermalSlopeEstimate, imb: CellImbalanceReport, cfg: ThermalRunawayConfig) -> tuple[str, ...]:
    checks = (
        (temp_c >= cfg.runaway_temp_c, "runaway_temp"),
        (cfg.critical_temp_c <= temp_c < cfg.runaway_temp_c, "critical_temp"),
        (cfg.warn_temp_c <= temp_c < cfg.critical_temp_c, "warn_temp"),
        (slope.slope_critical, "critical_slope"),
        (slope.slope_warn and not slope.slope_critical, "warn_slope"),
        (imb.imbalance_critical, "cell_imbalance_critical"),
        (imb.imbalance_warn and not imb.imbalance_critical, "cell_imbalance_warn"),
        (imb.under_voltage, "cell_under_voltage"),
    )
    return tuple(label for active, label in checks if active)


def classify_runaway_risk(
    pack_temp_c: float,
    slope: ThermalSlopeEstimate,
    imbalance: CellImbalanceReport,
    cfg: ThermalRunawayConfig = ThermalRunawayConfig(),
) -> tuple[RunawaySeverity, LandGuardAction, tuple[str, ...]]:
    """Classify composite thermal runaway risk from temperature, dT/dt, and cells."""
    validate_thermal_runaway_config(cfg)
    if not math.isfinite(pack_temp_c):
        raise ValueError("pack_temp_c must be finite")
    reasons = _collect_reasons(pack_temp_c, slope, imbalance, cfg)
    cell_crit = imbalance.imbalance_critical or imbalance.under_voltage
    if pack_temp_c >= cfg.runaway_temp_c or (slope.slope_critical and (pack_temp_c >= cfg.critical_temp_c or cell_crit)):
        return RunawaySeverity.EMERGENCY_LAND, LandGuardAction.EMERGENCY_LAND, reasons
    if pack_temp_c >= cfg.critical_temp_c or slope.slope_critical or cell_crit or (slope.slope_warn and (imbalance.imbalance_warn or pack_temp_c >= cfg.warn_temp_c)):
        return RunawaySeverity.WARNING, LandGuardAction.RETURN_TO_HOME, reasons
    if reasons:
        return RunawaySeverity.ADVISORY, LandGuardAction.REDUCE_LOAD, reasons
    return RunawaySeverity.NOMINAL, LandGuardAction.CONTINUE, reasons


class ThermalRunawayGuard:
    """Stateful early-warning and latched emergency-land guard for LiPo packs."""

    def __init__(self, config: ThermalRunawayConfig = ThermalRunawayConfig()) -> None:
        validate_thermal_runaway_config(config)
        self.config = config
        self._prev_sample: ThermalSample | None = None
        self._ema_slope: float | None = None
        self._confirm_count = 0
        self.emergency_land_latched = False

    def reset(self) -> None:
        """Clear filter history and unlatch emergency landing state."""
        self._prev_sample = None
        self._ema_slope = None
        self._confirm_count = 0
        self.emergency_land_latched = False

    def _apply_latch(
        self, pack_temp_c: float, severity: RunawaySeverity, action: LandGuardAction, reasons: tuple[str, ...]
    ) -> tuple[RunawaySeverity, LandGuardAction, tuple[str, ...]]:
        if pack_temp_c >= self.config.runaway_temp_c:
            self.emergency_land_latched = True
        elif severity == RunawaySeverity.EMERGENCY_LAND:
            self._confirm_count += 1
            if self._confirm_count >= self.config.latch_confirm_steps:
                self.emergency_land_latched = True
            else:
                severity, action = RunawaySeverity.WARNING, LandGuardAction.RETURN_TO_HOME
        else:
            self._confirm_count = 0
        if self.emergency_land_latched:
            return RunawaySeverity.EMERGENCY_LAND, LandGuardAction.EMERGENCY_LAND, reasons or ("emergency_land_latched",)
        return severity, action, reasons

    def evaluate(self, sample: ThermalSample) -> RunawayAssessment:
        """Process one telemetry sample and return the composite guard decision."""
        if not (math.isfinite(sample.timestamp_s) and math.isfinite(sample.pack_temp_c)):
            raise ValueError("sample timestamp_s and pack_temp_c must be finite")
        imbalance = analyze_cell_imbalance(sample.cell_voltages_v, self.config)
        if self._prev_sample is None:
            slope = ThermalSlopeEstimate(0.0, 0.0, 0.0, 0.0, False, False)
        else:
            dt_s = sample.timestamp_s - self._prev_sample.timestamp_s
            slope = compute_thermal_slope(self._prev_sample.pack_temp_c, sample.pack_temp_c, dt_s, self._ema_slope, self.config)
            self._ema_slope = slope.ema_slope_c_per_s
        severity, action, reasons = classify_runaway_risk(sample.pack_temp_c, slope, imbalance, self.config)
        severity, action, reasons = self._apply_latch(sample.pack_temp_c, severity, action, reasons)
        self._prev_sample = sample
        eta = estimate_time_to_runaway_s(sample.pack_temp_c, slope.ema_slope_c_per_s, self.config.runaway_temp_c)
        return RunawayAssessment(
            severity, action, reasons, sample.pack_temp_c, slope.ema_slope_c_per_s,
            imbalance.delta_v, imbalance.min_cell_v, eta, self.emergency_land_latched,
        )

