"""In-flight magnetic anomaly detection and heading fallback trigger."""

from __future__ import annotations

from dataclasses import dataclass
import math


def _require_finite(value: float, name: str) -> float:
    if not math.isfinite(value):
        raise ValueError(f"{name} must be finite")
    return float(value)


def _require_positive(value: float, name: str) -> float:
    val = _require_finite(value, name)
    if val <= 0.0:
        raise ValueError(f"{name} must be positive")
    return val


@dataclass(frozen=True)
class MagneticAnomalyConfig:
    """Thresholds and hysteresis settings for magnetometer rejection."""

    norm_enter_ratio: float = 0.12
    norm_exit_ratio: float = 0.06
    inclination_enter_deg: float = 12.0
    inclination_exit_deg: float = 6.0
    severe_norm_ratio: float = 0.35
    enter_confirm_samples: int = 3
    exit_confirm_samples: int = 5
    min_reject_dwell_s: float = 0.5
    min_reference_norm_nt: float = 10000.0

    def __post_init__(self) -> None:
        _require_positive(self.norm_exit_ratio, "norm_exit_ratio")
        _require_positive(self.norm_enter_ratio, "norm_enter_ratio")
        _require_positive(self.severe_norm_ratio, "severe_norm_ratio")
        _require_positive(self.inclination_exit_deg, "inclination_exit_deg")
        _require_positive(self.inclination_enter_deg, "inclination_enter_deg")
        _require_positive(self.min_reference_norm_nt, "min_reference_norm_nt")
        if _require_finite(self.min_reject_dwell_s, "min_reject_dwell_s") < 0.0:
            raise ValueError("min_reject_dwell_s must be non-negative")
        if self.norm_exit_ratio >= self.norm_enter_ratio or self.severe_norm_ratio < self.norm_enter_ratio:
            raise ValueError("require 0 < norm_exit_ratio < norm_enter_ratio <= severe_norm_ratio")
        if self.inclination_exit_deg >= self.inclination_enter_deg or self.inclination_enter_deg > 90.0:
            raise ValueError("require 0 < inclination_exit_deg < inclination_enter_deg <= 90")
        _require_finite(self.enter_confirm_samples, "enter_confirm_samples")
        _require_finite(self.exit_confirm_samples, "exit_confirm_samples")
        if self.enter_confirm_samples < 1 or self.exit_confirm_samples < 1:
            raise ValueError("confirm sample counts must be >= 1")


def field_norm_and_inclination(north_nt: float, east_nt: float, down_nt: float) -> tuple[float, float]:
    """Compute total field norm (nT) and inclination angle (deg) from NED components."""
    n = _require_finite(north_nt, "north_nt")
    e = _require_finite(east_nt, "east_nt")
    d = _require_finite(down_nt, "down_nt")
    horiz = math.hypot(n, e)
    total = math.hypot(horiz, d)
    if 0.0 < total <= 1e-12:
        raise ValueError("total field must exceed 1e-12")
    incl_deg = 0.0 if total <= 1e-12 else math.degrees(math.atan2(d, horiz))
    return total, incl_deg


def body_field_norm_and_inclination(
    bx_nt: float, by_nt: float, bz_nt: float, roll_rad: float = 0.0, pitch_rad: float = 0.0,
) -> tuple[float, float]:
    """Compute yaw-invariant field norm (nT) and tilt-compensated inclination (deg)."""
    bx = _require_finite(bx_nt, "bx_nt")
    by = _require_finite(by_nt, "by_nt")
    bz = _require_finite(bz_nt, "bz_nt")
    roll = _require_finite(roll_rad, "roll_rad")
    pitch = _require_finite(pitch_rad, "pitch_rad")
    total = math.sqrt(bx * bx + by * by + bz * bz)
    if 0.0 < total <= 1e-12:
        raise ValueError("field norm must exceed 1e-12")
    if total <= 1e-12:
        return 0.0, 0.0
    cp, sp = math.cos(pitch), math.sin(pitch)
    down_nt = -sp * bx + (cp * math.sin(roll)) * by + (cp * math.cos(roll)) * bz
    horiz = math.sqrt(max(0.0, total * total - down_nt * down_nt))
    return total, math.degrees(math.atan2(down_nt, horiz))


@dataclass(frozen=True)
class MagneticReference:
    """Expected local geomagnetic reference vector in NED nanotesla."""

    north_nt: float
    east_nt: float
    down_nt: float

    def __post_init__(self) -> None:
        total, _ = field_norm_and_inclination(self.north_nt, self.east_nt, self.down_nt)
        if total <= 0.0:
            raise ValueError("reference magnetic vector must be non-zero")

    @property
    def total_nt(self) -> float:
        """Total geomagnetic field intensity in nanotesla."""
        return field_norm_and_inclination(self.north_nt, self.east_nt, self.down_nt)[0]

    @property
    def inclination_deg(self) -> float:
        """Geomagnetic dip angle in degrees within [-90, 90]."""
        return field_norm_and_inclination(self.north_nt, self.east_nt, self.down_nt)[1]


@dataclass(frozen=True)
class MagneticResidual:
    """Field-norm and inclination residual check against reference."""

    measured_norm_nt: float
    reference_norm_nt: float
    norm_residual_nt: float
    norm_residual_ratio: float
    measured_inclination_deg: float
    reference_inclination_deg: float
    inclination_residual_deg: float
    enter_triggered: bool
    exit_clear: bool
    severe_triggered: bool
    reason: str


def evaluate_field_residual(
    measured_norm_nt: float,
    measured_inclination_deg: float,
    reference: MagneticReference,
    config: MagneticAnomalyConfig | None = None,
) -> MagneticResidual:
    """Evaluate field-norm and inclination residuals against reference bounds."""
    cfg = config or MagneticAnomalyConfig()
    meas_norm = _require_finite(measured_norm_nt, "measured_norm_nt")
    meas_incl = _require_finite(measured_inclination_deg, "measured_inclination_deg")
    if meas_norm < 0.0 or not (-90.0 <= meas_incl <= 90.0):
        raise ValueError("measured_norm_nt must be >= 0 and inclination in [-90, 90]")
    ref_norm, ref_incl = reference.total_nt, reference.inclination_deg
    norm_diff = meas_norm - ref_norm
    incl_diff = abs(meas_incl - ref_incl)
    if ref_norm < cfg.min_reference_norm_nt:
        return MagneticResidual(
            meas_norm, ref_norm, norm_diff, 1.0, meas_incl, ref_incl, incl_diff,
            True, False, True, "low_reference_norm",
        )
    norm_ratio = abs(norm_diff) / ref_norm
    norm_enter = norm_ratio >= cfg.norm_enter_ratio
    incl_enter = incl_diff >= cfg.inclination_enter_deg
    exit_clear = norm_ratio <= cfg.norm_exit_ratio and incl_diff <= cfg.inclination_exit_deg
    severe = norm_ratio >= cfg.severe_norm_ratio
    reason = "combined_residual" if (norm_enter and incl_enter) else (
        "norm_residual" if norm_enter else ("inclination_residual" if incl_enter else "ok")
    )
    return MagneticResidual(
        meas_norm, ref_norm, norm_diff, norm_ratio, meas_incl, ref_incl, incl_diff,
        norm_enter or incl_enter, exit_clear, severe, reason,
    )


@dataclass(frozen=True)
class MagneticAnomalyStatus:
    """Hysteresis magnetometer rejection and heading fallback state."""

    mag_rejected: bool
    heading_fallback_active: bool
    fallback_triggered_edge: bool
    heading_source: str
    anomaly_count: int
    recovery_count: int
    dwell_s: float
    residual: MagneticResidual


class MagneticAnomalyDetector:
    """Stateful in-flight hysteresis detector and heading fallback trigger."""

    def __init__(self, reference: MagneticReference, config: MagneticAnomalyConfig | None = None) -> None:
        self._ref = reference
        self._cfg = config or MagneticAnomalyConfig()
        self.reset()

    @property
    def mag_rejected(self) -> bool:
        """Whether the magnetometer is currently rejected due to magnetic anomaly."""
        return self._mag_rejected

    @property
    def heading_fallback_active(self) -> bool:
        """Whether downstream estimators should switch to fallback heading source."""
        return self._mag_rejected

    def reset(self) -> None:
        """Clear latched rejection and hysteresis counters."""
        self._mag_rejected = False
        self._anomaly_count = 0
        self._recovery_count = 0
        self._reject_dwell_s = 0.0

    def _step(self, residual: MagneticResidual, dt_s: float) -> MagneticAnomalyStatus:
        dt = _require_finite(dt_s, "dt_s")
        if dt < 0.0:
            raise ValueError("dt_s must be non-negative")
        prev = self._mag_rejected
        if not self._mag_rejected:
            self._anomaly_count = self._cfg.enter_confirm_samples if residual.severe_triggered else (
                self._anomaly_count + 1 if residual.enter_triggered else 0
            )
            if self._anomaly_count >= self._cfg.enter_confirm_samples:
                self._mag_rejected, self._recovery_count, self._reject_dwell_s = True, 0, 0.0
        else:
            self._reject_dwell_s += dt
            self._recovery_count = self._recovery_count + 1 if residual.exit_clear else 0
            if self._recovery_count >= self._cfg.exit_confirm_samples and self._reject_dwell_s >= self._cfg.min_reject_dwell_s:
                self.reset()
        source = "fallback" if self._mag_rejected else "magnetometer"
        return MagneticAnomalyStatus(
            self._mag_rejected, self._mag_rejected, (not prev and self._mag_rejected),
            source, self._anomaly_count, self._recovery_count, self._reject_dwell_s, residual,
        )

    def set_reference(self, reference: MagneticReference) -> None:
        """Update local geomagnetic reference vector during flight."""
        self._ref = reference

    def update_ned(
        self, north_nt: float, east_nt: float, down_nt: float, dt_s: float = 0.1,
    ) -> MagneticAnomalyStatus:
        """Evaluate an Earth-frame NED magnetometer sample and step hysteresis state."""
        norm_nt, incl_deg = field_norm_and_inclination(north_nt, east_nt, down_nt)
        residual = evaluate_field_residual(norm_nt, incl_deg, self._ref, self._cfg)
        return self._step(residual, dt_s)

    def update_body(
        self, bx_nt: float, by_nt: float, bz_nt: float,
        roll_rad: float = 0.0, pitch_rad: float = 0.0, dt_s: float = 0.1,
    ) -> MagneticAnomalyStatus:
        """Evaluate a body-frame magnetometer sample with roll/pitch tilt compensation."""
        norm_nt, incl_deg = body_field_norm_and_inclination(bx_nt, by_nt, bz_nt, roll_rad, pitch_rad)
        residual = evaluate_field_residual(norm_nt, incl_deg, self._ref, self._cfg)
        return self._step(residual, dt_s)


def detect_magnetic_anomaly(
    measured_ned_nt: tuple[float, float, float],
    reference: MagneticReference,
    config: MagneticAnomalyConfig | None = None,
) -> MagneticResidual:
    """Run stateless norm and inclination residual check on one NED sample."""
    norm_nt, incl_deg = field_norm_and_inclination(*measured_ned_nt)
    return evaluate_field_residual(norm_nt, incl_deg, reference, config)
