"""Airframe icing and pitot blockage detector with descend/RTH guard."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math


class IcingSeverity(str, Enum):
    """Airframe icing and pitot blockage severity levels."""

    NOMINAL = "nominal"
    ADVISORY = "advisory"
    WARNING = "warning"
    CRITICAL = "critical"


class IcingGuardAction(str, Enum):
    """Flight safety action recommended by the icing guard."""

    CONTINUE = "continue"
    ENABLE_PITOT_HEAT = "enable_pitot_heat"
    DESCEND_WARM_LAYER = "descend_warm_layer"
    RETURN_TO_HOME = "return_to_home"


@dataclass(frozen=True)
class IcingGuardConfig:
    """Validated thresholds for icing risk, thrust drop, and pitot residual."""

    icing_min_oat_c: float = -20.0
    icing_max_oat_c: float = 2.0
    severe_min_oat_c: float = -12.0
    severe_max_oat_c: float = 0.0
    dewpoint_spread_warn_c: float = 3.0
    dewpoint_spread_severe_c: float = 1.5
    thrust_drop_warn_ratio: float = 0.12
    thrust_drop_critical_ratio: float = 0.25
    pitot_residual_warn_mps: float = 3.5
    pitot_residual_critical_mps: float = 6.5
    min_expected_airspeed_mps: float = 8.0
    ema_alpha: float = 0.40
    latch_confirm_steps: int = 2


def validate_icing_guard_config(cfg: IcingGuardConfig) -> None:
    """Validate OAT bands, dew-point spread, thrust drop, and pitot thresholds."""
    vals = (
        cfg.icing_min_oat_c, cfg.icing_max_oat_c, cfg.severe_min_oat_c,
        cfg.severe_max_oat_c, cfg.dewpoint_spread_warn_c, cfg.dewpoint_spread_severe_c,
        cfg.thrust_drop_warn_ratio, cfg.thrust_drop_critical_ratio,
        cfg.pitot_residual_warn_mps, cfg.pitot_residual_critical_mps,
        cfg.min_expected_airspeed_mps, cfg.ema_alpha,
    )
    if not all(math.isfinite(v) for v in vals):
        raise ValueError("all numeric configuration values must be finite")
    if not (cfg.icing_min_oat_c <= cfg.severe_min_oat_c < cfg.severe_max_oat_c <= cfg.icing_max_oat_c):
        raise ValueError("OAT bands must satisfy icing_min <= severe_min < severe_max <= icing_max")
    if not (0.0 < cfg.dewpoint_spread_severe_c < cfg.dewpoint_spread_warn_c):
        raise ValueError("dewpoint spreads must satisfy 0 < severe < warn")
    if not (0.0 < cfg.thrust_drop_warn_ratio < cfg.thrust_drop_critical_ratio <= 1.0):
        raise ValueError("thrust drop ratios must satisfy 0 < warn < critical <= 1")
    if not (0.0 < cfg.pitot_residual_warn_mps < cfg.pitot_residual_critical_mps):
        raise ValueError("pitot residual thresholds must satisfy 0 < warn < critical")
    if cfg.min_expected_airspeed_mps <= 0.0 or not (0.0 < cfg.ema_alpha <= 1.0):
        raise ValueError("min_expected_airspeed_mps > 0 and ema_alpha in (0, 1] required")
    if cfg.latch_confirm_steps < 1:
        raise ValueError("latch_confirm_steps must be >= 1")


@dataclass(frozen=True)
class IcingSample:
    """Timestamped airframe icing, thrust efficiency, and airspeed sample."""

    timestamp_s: float
    oat_c: float
    dew_point_c: float
    pitot_airspeed_mps: float
    groundspeed_mps: float
    nominal_thrust_n: float
    actual_thrust_n: float
    wind_head_mps: float = 0.0


@dataclass(frozen=True)
class AtmosphericIcingReport:
    """OAT and dew-point spread icing risk diagnostic summary."""

    oat_c: float
    dew_point_c: float
    spread_c: float
    in_icing_band: bool
    in_severe_band: bool
    moisture_warn: bool
    moisture_severe: bool
    risk_score: float


def assess_atmospheric_icing(
    oat_c: float,
    dew_point_c: float,
    cfg: IcingGuardConfig = IcingGuardConfig(),
) -> AtmosphericIcingReport:
    """Evaluate airframe icing risk from outside air temperature and dew point."""
    validate_icing_guard_config(cfg)
    if not (math.isfinite(oat_c) and math.isfinite(dew_point_c)):
        raise ValueError("oat_c and dew_point_c must be finite")
    spread_c = oat_c - dew_point_c
    in_icing = cfg.icing_min_oat_c <= oat_c <= cfg.icing_max_oat_c
    in_severe = cfg.severe_min_oat_c <= oat_c <= cfg.severe_max_oat_c
    moist_warn = spread_c <= cfg.dewpoint_spread_warn_c
    moist_severe = spread_c <= cfg.dewpoint_spread_severe_c
    score = 0.0
    if in_icing and moist_warn:
        score = 0.5 + (0.25 if in_severe else 0.0) + (0.25 if moist_severe else 0.0)
    return AtmosphericIcingReport(
        oat_c=oat_c, dew_point_c=dew_point_c, spread_c=spread_c,
        in_icing_band=in_icing, in_severe_band=in_severe,
        moisture_warn=moist_warn, moisture_severe=moist_severe, risk_score=score,
    )


@dataclass(frozen=True)
class ThrustEfficiencyReport:
    """Propeller and airframe thrust-efficiency degradation summary."""

    efficiency_ratio: float
    drop_ratio: float
    ema_drop_ratio: float
    drop_warn: bool
    drop_critical: bool


def analyze_thrust_efficiency(
    nominal_thrust_n: float,
    actual_thrust_n: float,
    prev_ema_drop: float | None = None,
    cfg: IcingGuardConfig = IcingGuardConfig(),
) -> ThrustEfficiencyReport:
    """Compute instantaneous and EMA-smoothed thrust-efficiency drop ratio."""
    validate_icing_guard_config(cfg)
    if not (math.isfinite(nominal_thrust_n) and math.isfinite(actual_thrust_n)):
        raise ValueError("thrust values must be finite")
    if nominal_thrust_n <= 0.0 or actual_thrust_n < 0.0:
        raise ValueError("nominal_thrust_n must be > 0 and actual_thrust_n >= 0")
    if prev_ema_drop is not None and (not math.isfinite(prev_ema_drop) or prev_ema_drop < 0.0):
        raise ValueError("prev_ema_drop must be finite and non-negative")
    efficiency = actual_thrust_n / nominal_thrust_n
    drop = max(0.0, 1.0 - efficiency)
    ema = drop if prev_ema_drop is None else cfg.ema_alpha * drop + (1.0 - cfg.ema_alpha) * prev_ema_drop
    return ThrustEfficiencyReport(
        efficiency_ratio=efficiency,
        drop_ratio=drop,
        ema_drop_ratio=ema,
        drop_warn=ema >= cfg.thrust_drop_warn_ratio,
        drop_critical=ema >= cfg.thrust_drop_critical_ratio,
    )


@dataclass(frozen=True)
class PitotResidualReport:
    """Pitot airspeed versus wind-compensated groundspeed residual summary."""

    expected_airspeed_mps: float
    signed_error_mps: float
    residual_mps: float
    ema_residual_mps: float
    residual_warn: bool
    residual_critical: bool
    blockage_suspected: bool


def analyze_pitot_residual(
    pitot_airspeed_mps: float,
    groundspeed_mps: float,
    wind_head_mps: float = 0.0,
    prev_ema_residual: float | None = None,
    cfg: IcingGuardConfig = IcingGuardConfig(),
) -> PitotResidualReport:
    """Detect pitot blockage from pitot airspeed vs groundspeed residual."""
    validate_icing_guard_config(cfg)
    if not all(math.isfinite(v) for v in (pitot_airspeed_mps, groundspeed_mps, wind_head_mps)):
        raise ValueError("airspeed, groundspeed, and wind_head_mps must be finite")
    if pitot_airspeed_mps < 0.0 or groundspeed_mps < 0.0:
        raise ValueError("pitot_airspeed_mps and groundspeed_mps must be non-negative")
    if prev_ema_residual is not None and (not math.isfinite(prev_ema_residual) or prev_ema_residual < 0.0):
        raise ValueError("prev_ema_residual must be finite and non-negative")
    expected = max(0.0, groundspeed_mps + wind_head_mps)
    signed_err = pitot_airspeed_mps - expected
    residual = abs(signed_err)
    if prev_ema_residual is None:
        ema = residual
    elif residual == prev_ema_residual:
        ema = residual
    else:
        ema = cfg.ema_alpha * residual + (1.0 - cfg.ema_alpha) * prev_ema_residual
    active = expected >= cfg.min_expected_airspeed_mps
    warn = active and ema >= cfg.pitot_residual_warn_mps
    crit = active and ema >= cfg.pitot_residual_critical_mps
    return PitotResidualReport(
        expected_airspeed_mps=expected, signed_error_mps=signed_err,
        residual_mps=residual, ema_residual_mps=ema,
        residual_warn=warn, residual_critical=crit, blockage_suspected=warn,
    )


@dataclass(frozen=True)
class IcingAssessment:
    """Composite airframe icing and pitot blockage guard output."""

    severity: IcingSeverity
    action: IcingGuardAction
    reasons: tuple[str, ...]
    icing_risk_score: float
    ema_thrust_drop_ratio: float
    ema_pitot_residual_mps: float
    pitot_blockage_suspected: bool
    rth_latched: bool


def _collect_icing_reasons(
    atmo: AtmosphericIcingReport,
    thrust: ThrustEfficiencyReport,
    pitot: PitotResidualReport,
) -> tuple[str, ...]:
    atmo_active = atmo.in_icing_band and atmo.moisture_warn
    atmo_severe = atmo.in_severe_band and atmo.moisture_severe
    checks = (
        (atmo_severe, "severe_icing_band"),
        (atmo_active and not atmo_severe, "icing_band"),
        (thrust.drop_critical, "thrust_drop_critical"),
        (thrust.drop_warn and not thrust.drop_critical, "thrust_drop_warn"),
        (pitot.residual_critical, "pitot_blockage_critical"),
        (pitot.residual_warn and not pitot.residual_critical, "pitot_blockage_warn"),
    )
    return tuple(label for active, label in checks if active)


def classify_icing_risk(
    atmo: AtmosphericIcingReport,
    thrust: ThrustEfficiencyReport,
    pitot: PitotResidualReport,
) -> tuple[IcingSeverity, IcingGuardAction, tuple[str, ...]]:
    """Classify composite icing and pitot blockage risk into flight action."""
    reasons = _collect_icing_reasons(atmo, thrust, pitot)
    atmo_active = atmo.in_icing_band and atmo.moisture_warn
    atmo_severe = atmo.in_severe_band and atmo.moisture_severe
    if (pitot.residual_critical and (atmo_active or thrust.drop_warn)) or (atmo_severe and thrust.drop_critical):
        return IcingSeverity.CRITICAL, IcingGuardAction.RETURN_TO_HOME, reasons
    if (atmo_active and (thrust.drop_warn or pitot.residual_warn)) or atmo_severe:
        return IcingSeverity.WARNING, IcingGuardAction.DESCEND_WARM_LAYER, reasons
    if pitot.residual_critical or thrust.drop_critical:
        return IcingSeverity.WARNING, IcingGuardAction.RETURN_TO_HOME, reasons
    if reasons:
        return IcingSeverity.ADVISORY, IcingGuardAction.ENABLE_PITOT_HEAT, reasons
    return IcingSeverity.NOMINAL, IcingGuardAction.CONTINUE, reasons


class IcingGuard:
    """Stateful EMA-smoothed airframe icing and pitot blockage guard."""

    def __init__(self, config: IcingGuardConfig = IcingGuardConfig()) -> None:
        validate_icing_guard_config(config)
        self.config = config
        self._prev_ts: float | None = None
        self._ema_thrust_drop: float | None = None
        self._ema_pitot_residual: float | None = None
        self._confirm_count = 0
        self.rth_latched = False

    def reset(self) -> None:
        """Clear filter history and unlatch return-to-home state."""
        self._prev_ts = None
        self._ema_thrust_drop = None
        self._ema_pitot_residual = None
        self._confirm_count = 0
        self.rth_latched = False

    def _apply_latch(
        self, severity: IcingSeverity, action: IcingGuardAction, reasons: tuple[str, ...]
    ) -> tuple[IcingSeverity, IcingGuardAction, tuple[str, ...]]:
        if severity == IcingSeverity.CRITICAL:
            self._confirm_count += 1
            if self._confirm_count >= self.config.latch_confirm_steps:
                self.rth_latched = True
            else:
                severity, action = IcingSeverity.WARNING, IcingGuardAction.DESCEND_WARM_LAYER
        else:
            self._confirm_count = 0
        if self.rth_latched:
            return IcingSeverity.CRITICAL, IcingGuardAction.RETURN_TO_HOME, reasons or ("rth_latched",)
        return severity, action, reasons

    def evaluate(self, sample: IcingSample) -> IcingAssessment:
        """Process one telemetry sample and return the composite guard action."""
        if not math.isfinite(sample.timestamp_s):
            raise ValueError("sample timestamp_s must be finite")
        if self._prev_ts is not None and sample.timestamp_s <= self._prev_ts:
            raise ValueError("sample timestamp_s must be strictly increasing")
        atmo = assess_atmospheric_icing(sample.oat_c, sample.dew_point_c, self.config)
        thrust = analyze_thrust_efficiency(sample.nominal_thrust_n, sample.actual_thrust_n, self._ema_thrust_drop, self.config)
        pitot = analyze_pitot_residual(sample.pitot_airspeed_mps, sample.groundspeed_mps, sample.wind_head_mps, self._ema_pitot_residual, self.config)
        self._prev_ts = sample.timestamp_s
        self._ema_thrust_drop, self._ema_pitot_residual = thrust.ema_drop_ratio, pitot.ema_residual_mps
        sev, act, reasons = self._apply_latch(*classify_icing_risk(atmo, thrust, pitot))
        return IcingAssessment(sev, act, reasons, atmo.risk_score, thrust.ema_drop_ratio, pitot.ema_residual_mps, pitot.blockage_suspected, self.rth_latched)
