"""Cold-weather LiPo pre-heat and thermal floor guard."""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass
from enum import Enum
import math


class HeaterControlMode(str, Enum):
    """Battery heater duty control strategy."""

    PID = "pid"
    BANG_BANG = "bang_bang"


class ThermalPhase(str, Enum):
    """Operational battery heating and cold-protection phase."""

    IDLE = "idle"
    PREFLIGHT_WARMUP = "preflight_warmup"
    READY = "ready"
    IN_FLIGHT_FLOOR = "in_flight_floor"
    CRITICAL_COLD = "critical_cold"
    CUTOUT = "cutout"


@dataclass(frozen=True)
class BatteryHeaterConfig:
    """Configuration for LiPo cold-weather heating and low-temperature derating."""

    preflight_target_c: float = 18.0
    preflight_min_temp_c: float = 12.0
    inflight_floor_c: float = 10.0
    derate_below_temp_c: float = 10.0
    severe_cold_temp_c: float = -5.0
    cutout_max_temp_c: float = 35.0
    hysteresis_c: float = 1.5
    kp: float = 0.12
    ki: float = 0.02
    kd: float = 0.05
    integral_limit: float = 10.0
    max_duty: float = 1.0
    max_heater_power_w: float = 45.0
    min_derate_factor: float = 0.25
    nominal_max_discharge_c: float = 25.0
    min_cell_voltage_v: float = 3.55
    max_cell_spread_v: float = 0.12
    min_preflight_soc_pct: float = 30.0
    min_heater_soc_pct: float = 15.0
    heat_capacity_j_per_k: float = 850.0
    thermal_resistance_k_per_w: float = 2.0
    default_mode: HeaterControlMode = HeaterControlMode.PID


def validate_battery_heater_config(cfg: BatteryHeaterConfig) -> None:
    """Validate thermal thresholds, PID gains, power bounds, and cell gates."""
    numeric = (
        cfg.preflight_target_c, cfg.preflight_min_temp_c, cfg.inflight_floor_c,
        cfg.derate_below_temp_c, cfg.severe_cold_temp_c, cfg.cutout_max_temp_c,
        cfg.hysteresis_c, cfg.kp, cfg.ki, cfg.kd, cfg.integral_limit, cfg.max_duty,
        cfg.max_heater_power_w, cfg.min_derate_factor, cfg.nominal_max_discharge_c,
        cfg.min_cell_voltage_v, cfg.max_cell_spread_v, cfg.min_preflight_soc_pct,
        cfg.min_heater_soc_pct, cfg.heat_capacity_j_per_k, cfg.thermal_resistance_k_per_w,
    )
    if not all(math.isfinite(v) for v in numeric):
        raise ValueError("all numeric heater configuration fields must be finite")
    if not (cfg.severe_cold_temp_c < cfg.derate_below_temp_c < cfg.cutout_max_temp_c):
        raise ValueError("temperatures must satisfy severe_cold < derate_below < cutout_max")
    if not (cfg.inflight_floor_c <= cfg.preflight_min_temp_c <= cfg.preflight_target_c < cfg.cutout_max_temp_c):
        raise ValueError("targets must satisfy inflight_floor <= preflight_min <= preflight_target < cutout_max")
    if cfg.hysteresis_c <= 0.0 or cfg.integral_limit < 0.0 or min(cfg.kp, cfg.ki, cfg.kd) < 0.0:
        raise ValueError("hysteresis must be positive and PID gains/integral_limit non-negative")
    if not (0.0 < cfg.max_duty <= 1.0) or cfg.max_heater_power_w <= 0.0:
        raise ValueError("max_duty must be in (0, 1] and max_heater_power_w must be positive")
    if not (0.0 < cfg.min_derate_factor <= 1.0) or cfg.nominal_max_discharge_c <= 0.0:
        raise ValueError("min_derate_factor must be in (0, 1] and nominal_max_discharge_c positive")
    if not (0.0 < cfg.min_cell_voltage_v < 4.5) or cfg.max_cell_spread_v <= 0.0:
        raise ValueError("cell voltage bounds must be valid and max_cell_spread_v positive")
    if not (0.0 <= cfg.min_heater_soc_pct <= cfg.min_preflight_soc_pct <= 100.0):
        raise ValueError("SoC thresholds must satisfy 0 <= min_heater <= min_preflight <= 100")
    if cfg.heat_capacity_j_per_k <= 0.0 or cfg.thermal_resistance_k_per_w <= 0.0:
        raise ValueError("heat_capacity_j_per_k and thermal_resistance_k_per_w must be positive")


@dataclass(frozen=True)
class BatteryThermalTelemetry:
    """Timestamped battery thermal and cell state telemetry."""

    timestamp_s: float
    pack_temp_c: float
    ambient_c: float
    cell_voltages_v: tuple[float, ...]
    soc_pct: float
    in_flight: bool = False
    heater_fault: bool = False


@dataclass(frozen=True)
class PreflightGateResult:
    """Pre-flight thermal and electrical readiness assessment."""

    ready: bool
    min_cell_v: float
    cell_spread_v: float
    eta_to_ready_s: float | None
    reasons: tuple[str, ...]


@dataclass(frozen=True)
class BatteryHeaterCommand:
    """Computed heater duty, readiness gate, and in-flight derating output."""

    heater_duty: float
    heater_power_w: float
    target_temp_c: float
    mode: HeaterControlMode
    phase: ThermalPhase
    preflight: PreflightGateResult
    derate_factor: float
    max_discharge_c: float
    reasons: tuple[str, ...]


def _validate_telemetry(sample: BatteryThermalTelemetry) -> None:
    if not all(math.isfinite(v) for v in (sample.timestamp_s, sample.pack_temp_c, sample.ambient_c, sample.soc_pct)):
        raise ValueError("telemetry timestamp, temperatures, and SoC must be finite")
    if not (0.0 <= sample.soc_pct <= 100.0):
        raise ValueError("soc_pct must be within [0, 100]")
    if not sample.cell_voltages_v or any(not math.isfinite(v) or v <= 0.0 for v in sample.cell_voltages_v):
        raise ValueError("cell_voltages_v must be non-empty with positive finite voltages")


def compute_bang_bang_duty(
    temp_c: float,
    target_c: float,
    hysteresis_c: float,
    was_active: bool,
    max_duty: float = 1.0,
) -> tuple[float, bool]:
    """Compute hysteresis bang-bang heater duty and latched active state."""
    if not math.isfinite(temp_c):
        raise ValueError("temp_c must be finite")
    if not math.isfinite(hysteresis_c):
        raise ValueError("hysteresis_c must be finite")
    if not math.isfinite(target_c):
        raise ValueError("target_c must be finite")
    if not math.isfinite(max_duty):
        raise ValueError("max_duty must be finite")
    if temp_c <= target_c - hysteresis_c:
        return max_duty, True
    if temp_c >= target_c:
        return 0.0, False
    return (max_duty if was_active else 0.0), was_active


def compute_cold_derating(
    temp_c: float,
    cfg: BatteryHeaterConfig = BatteryHeaterConfig(),
) -> float:
    """Compute piecewise-linear discharge derating factor in [min_derate_factor, 1.0]."""
    validate_battery_heater_config(cfg)
    if not math.isfinite(temp_c):
        raise ValueError("temp_c must be finite")
    if temp_c >= cfg.derate_below_temp_c:
        return 1.0
    if temp_c <= cfg.severe_cold_temp_c:
        return cfg.min_derate_factor
    span = cfg.derate_below_temp_c - cfg.severe_cold_temp_c
    ratio = (cfg.derate_below_temp_c - temp_c) / span
    return 1.0 - ratio * (1.0 - cfg.min_derate_factor)


def step_heater_thermal_plant(
    temp_c: float,
    ambient_c: float,
    heater_power_w: float,
    dt_s: float,
    cfg: BatteryHeaterConfig = BatteryHeaterConfig(),
) -> float:
    """Advance pack temperature over dt_s using a single-node RC thermal model."""
    validate_battery_heater_config(cfg)
    if not all(math.isfinite(v) for v in (temp_c, ambient_c, heater_power_w, dt_s)):
        raise ValueError("temp_c, ambient_c, heater_power_w, and dt_s must be finite")
    if dt_s <= 0.0 or heater_power_w < 0.0:
        raise ValueError("dt_s must be positive and heater_power_w non-negative")
    cooling_w = (temp_c - ambient_c) / cfg.thermal_resistance_k_per_w
    d_temp = ((heater_power_w - cooling_w) / cfg.heat_capacity_j_per_k) * dt_s
    return temp_c + d_temp


def evaluate_preflight_gate(
    sample: BatteryThermalTelemetry,
    cfg: BatteryHeaterConfig = BatteryHeaterConfig(),
) -> PreflightGateResult:
    """Evaluate cold-weather pre-flight readiness gate and warmup ETA."""
    validate_battery_heater_config(cfg)
    _validate_telemetry(sample)
    min_v = min(sample.cell_voltages_v)
    spread_v = max(sample.cell_voltages_v) - min_v
    reasons: list[str] = []
    if sample.heater_fault:
        reasons.append("heater_fault")
    if sample.pack_temp_c < cfg.preflight_min_temp_c:
        reasons.append("pack_below_preflight_min_temp")
    if min_v < cfg.min_cell_voltage_v:
        reasons.append("cell_under_voltage")
    if spread_v > cfg.max_cell_spread_v:
        reasons.append("cell_imbalance_high")
    if sample.soc_pct < cfg.min_preflight_soc_pct:
        reasons.append("soc_below_preflight_min")

    eta_s: float | None = 0.0
    if sample.pack_temp_c >= cfg.cutout_max_temp_c:
        reasons.append("over_temp_cutout")
        eta_s = None
    elif sample.pack_temp_c < cfg.preflight_min_temp_c:
        if sample.heater_fault or sample.soc_pct < cfg.min_heater_soc_pct:
            eta_s = None
        else:
            max_p = cfg.max_heater_power_w * cfg.max_duty
            avg_t = 0.5 * (sample.pack_temp_c + cfg.preflight_min_temp_c)
            net_p = max_p - (avg_t - sample.ambient_c) / cfg.thermal_resistance_k_per_w
            if net_p <= 0.0:
                eta_s = None
            else:
                eta_s = (cfg.preflight_min_temp_c - sample.pack_temp_c) * cfg.heat_capacity_j_per_k / net_p

    return PreflightGateResult(
        ready=len(reasons) == 0,
        min_cell_v=min_v,
        cell_spread_v=spread_v,
        eta_to_ready_s=eta_s,
        reasons=tuple(reasons),
    )


class BatteryHeaterController:
    """Stateful cold-weather battery heater and thermal floor controller."""

    def __init__(self, cfg: BatteryHeaterConfig | None = None) -> None:
        self._cfg = cfg or BatteryHeaterConfig()
        validate_battery_heater_config(self._cfg)
        self._integral = 0.0
        self._prev_error: float | None = None
        self._last_timestamp_s: float | None = None
        self._bang_bang_active = False
        self._last_duty = 0.0

    @property
    def config(self) -> BatteryHeaterConfig:
        return self._cfg

    @property
    def integral(self) -> float:
        return self._integral

    @property
    def last_duty(self) -> float:
        return self._last_duty

    @property
    def bang_bang_active(self) -> bool:
        return self._bang_bang_active

    def reset(self) -> None:
        """Reset PID integrator, hysteresis latch, and timestamp state."""
        self._integral = 0.0
        self._prev_error = None
        self._last_timestamp_s = None
        self._bang_bang_active = False
        self._last_duty = 0.0

    def _compute_pid_duty(self, error_c: float, dt_s: float | None) -> float:
        deriv = 0.0
        if dt_s is not None and dt_s > 0.0:
            if self._prev_error is not None:
                deriv = (error_c - self._prev_error) / dt_s
            cand_i = max(-self._cfg.integral_limit, min(self._cfg.integral_limit, self._integral + error_c * dt_s))
            raw = self._cfg.kp * error_c + self._cfg.ki * cand_i + self._cfg.kd * deriv
            if (0.0 < raw < self._cfg.max_duty) or (raw >= self._cfg.max_duty and error_c < 0.0) or (raw <= 0.0 and error_c > 0.0):
                self._integral = cand_i
        self._prev_error = error_c
        raw_cmd = self._cfg.kp * error_c + self._cfg.ki * self._integral + self._cfg.kd * deriv
        return max(0.0, min(self._cfg.max_duty, raw_cmd))


    def _check_cutout(self, sample: BatteryThermalTelemetry) -> str | None:
        if sample.heater_fault:
            return "heater_fault"
        if sample.pack_temp_c >= self._cfg.cutout_max_temp_c:
            return "over_temp_cutout"
        if sample.soc_pct < self._cfg.min_heater_soc_pct:
            return "low_soc_heater_cutout"
        return None

    def _classify_phase(
        self,
        sample: BatteryThermalTelemetry,
        preflight: PreflightGateResult,
        duty: float,
        derate: float,
        reasons: list[str],
    ) -> ThermalPhase:
        if sample.pack_temp_c <= self._cfg.severe_cold_temp_c:
            reasons.append("severe_cold_derating")
            return ThermalPhase.CRITICAL_COLD
        if sample.in_flight:
            if derate < 1.0:
                reasons.append("inflight_cold_derating")
            if duty > 0.0 or sample.pack_temp_c < self._cfg.inflight_floor_c:
                return ThermalPhase.IN_FLIGHT_FLOOR
            return ThermalPhase.IDLE
        return ThermalPhase.READY if preflight.ready else ThermalPhase.PREFLIGHT_WARMUP


    def step(
        self,
        sample: BatteryThermalTelemetry,
        mode: HeaterControlMode | None = None,
    ) -> BatteryHeaterCommand:
        """Advance heater controller one telemetry step and return duty and derating."""
        _validate_telemetry(sample)
        if self._last_timestamp_s is not None and sample.timestamp_s <= self._last_timestamp_s:
            raise ValueError("timestamp_s must be strictly increasing")
        dt_s = None if self._last_timestamp_s is None else sample.timestamp_s - self._last_timestamp_s
        self._last_timestamp_s = sample.timestamp_s

        active_mode = mode or self._cfg.default_mode
        preflight = evaluate_preflight_gate(sample, self._cfg)
        target_c = self._cfg.inflight_floor_c if sample.in_flight else self._cfg.preflight_target_c
        derate = compute_cold_derating(sample.pack_temp_c, self._cfg)
        max_discharge_c = self._cfg.nominal_max_discharge_c * derate
        reasons = list(preflight.reasons) if not sample.in_flight else []

        cutout_reason = self._check_cutout(sample)
        if cutout_reason is not None:
            self._integral = 0.0
            self._prev_error = None
            self._bang_bang_active = False
            self._last_duty = 0.0
            if cutout_reason not in reasons:
                reasons.append(cutout_reason)
            return BatteryHeaterCommand(0.0, 0.0, target_c, active_mode, ThermalPhase.CUTOUT, preflight, derate, max_discharge_c, tuple(reasons))

        if active_mode == HeaterControlMode.PID:
            duty = self._compute_pid_duty(target_c - sample.pack_temp_c, dt_s)
        else:
            duty, self._bang_bang_active = compute_bang_bang_duty(
                sample.pack_temp_c, target_c, self._cfg.hysteresis_c, self._bang_bang_active, self._cfg.max_duty
            )
        self._last_duty = duty
        phase = self._classify_phase(sample, preflight, duty, derate, reasons)
        return BatteryHeaterCommand(
            duty, duty * self._cfg.max_heater_power_w, target_c, active_mode,
            phase, preflight, derate, max_discharge_c, tuple(reasons),
        )
