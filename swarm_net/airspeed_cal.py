"""Pitot-static airspeed calibration and IAS/CAS/TAS conversion utilities."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Sequence

ISA_SEA_LEVEL_DENSITY_KG_M3 = 1.225
ISA_SEA_LEVEL_PRESSURE_PA = 101325.0
ISA_SEA_LEVEL_TEMP_K = 288.15
ISA_LAPSE_RATE_K_PER_M = 0.0065
AIR_GAS_CONSTANT = 287.05287
GRAVITY = 9.80665
GAMMA_AIR = 1.4
TROPOPAUSE_ALTITUDE_M = 11000.0
MAX_ISA_ALTITUDE_M = 20000.0
ISA_SPEED_OF_SOUND_MPS = math.sqrt(GAMMA_AIR * AIR_GAS_CONSTANT * ISA_SEA_LEVEL_TEMP_K)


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
class PitotCalParams:
    """Pitot-static sensor calibration parameters."""

    scale_factor: float = 1.0
    zero_offset_pa: float = 0.0
    position_scale: float = 1.0
    position_offset_mps: float = 0.0
    min_dp_pa: float = 0.0

    def __post_init__(self) -> None:
        _require_positive(self.scale_factor, "scale_factor")
        _require_finite(self.zero_offset_pa, "zero_offset_pa")
        _require_positive(self.position_scale, "position_scale")
        _require_finite(self.position_offset_mps, "position_offset_mps")
        _require_finite(self.min_dp_pa, "min_dp_pa")
        if self.min_dp_pa < 0.0:
            raise ValueError("min_dp_pa must be non-negative")

    def apply_dp(self, raw_dp_pa: float) -> float:
        """Apply zero-offset removal, scale correction, and deadband clamp."""
        raw = _require_finite(raw_dp_pa, "raw_dp_pa")
        dp = (raw - self.zero_offset_pa) * self.scale_factor
        return 0.0 if dp <= self.min_dp_pa else dp


@dataclass(frozen=True)
class AirspeedSample:
    """Converted airspeed sample across IAS, CAS, EAS, and TAS."""

    ias_mps: float
    cas_mps: float
    tas_mps: float
    eas_mps: float
    mach: float
    calibrated_dp_pa: float
    air_density_kg_m3: float


@dataclass(frozen=True)
class PitotCalEstimate:
    """Result of pitot-static scale-factor and zero-offset estimation."""

    params: PitotCalParams
    sample_count: int
    rmse_dp_pa: float
    rmse_tas_mps: float
    r_squared: float


def air_density_from_pressure_temp(
    static_pressure_pa: float,
    temp_c: float = 15.0,
) -> float:
    """Compute dry air density (kg/m^3) from static pressure and temperature."""
    pressure = _require_positive(static_pressure_pa, "static_pressure_pa")
    temp_k = _require_positive(_require_finite(temp_c, "temp_c") + 273.15, "temp_k")
    if static_pressure_pa == ISA_SEA_LEVEL_PRESSURE_PA and temp_c == 15.0:
        return ISA_SEA_LEVEL_DENSITY_KG_M3
    return pressure / (AIR_GAS_CONSTANT * temp_k)


def speed_of_sound(temp_c: float = 15.0) -> float:
    """Compute local speed of sound (m/s) in dry air at temp_c."""
    temp_k = _require_positive(_require_finite(temp_c, "temp_c") + 273.15, "temp_k")
    return math.sqrt(GAMMA_AIR * AIR_GAS_CONSTANT * temp_k)


def isa_pressure_temp(altitude_m: float, temp_offset_c: float = 0.0) -> tuple[float, float]:
    """Return ISA static pressure (Pa) and ambient temperature (C) at altitude_m."""
    alt = _require_finite(altitude_m, "altitude_m")
    offset = _require_finite(temp_offset_c, "temp_offset_c")
    if alt < -500.0 or alt > MAX_ISA_ALTITUDE_M:
        raise ValueError(f"altitude_m must be in [-500, {MAX_ISA_ALTITUDE_M}]")
    exp = GRAVITY / (AIR_GAS_CONSTANT * ISA_LAPSE_RATE_K_PER_M)
    if alt <= TROPOPAUSE_ALTITUDE_M:
        temp_isa = ISA_SEA_LEVEL_TEMP_K - ISA_LAPSE_RATE_K_PER_M * alt
        pressure = ISA_SEA_LEVEL_PRESSURE_PA * (temp_isa / ISA_SEA_LEVEL_TEMP_K) ** exp
    else:
        t_trop = ISA_SEA_LEVEL_TEMP_K - ISA_LAPSE_RATE_K_PER_M * TROPOPAUSE_ALTITUDE_M
        p_trop = ISA_SEA_LEVEL_PRESSURE_PA * (t_trop / ISA_SEA_LEVEL_TEMP_K) ** exp
        pressure = p_trop * math.exp(-GRAVITY * (alt - TROPOPAUSE_ALTITUDE_M) / (AIR_GAS_CONSTANT * t_trop))
        temp_isa = t_trop
    return pressure, (temp_isa + offset) - 273.15


def dp_to_ias(dp_pa: float, sea_level_density: float = ISA_SEA_LEVEL_DENSITY_KG_M3) -> float:
    """Convert differential pressure (Pa) to indicated airspeed (m/s)."""
    dp = _require_finite(dp_pa, "dp_pa")
    rho0 = _require_positive(sea_level_density, "sea_level_density")
    return 0.0 if dp <= 0.0 else math.sqrt(2.0 * dp / rho0)


def ias_to_dp(ias_mps: float, sea_level_density: float = ISA_SEA_LEVEL_DENSITY_KG_M3) -> float:
    """Convert indicated airspeed (m/s) to incompressible dynamic pressure (Pa)."""
    ias = _require_finite(ias_mps, "ias_mps")
    rho0 = _require_positive(sea_level_density, "sea_level_density")
    if ias < 0.0:
        raise ValueError("ias_mps must be non-negative")
    return 0.5 * rho0 * ias * ias


def dp_to_cas(dp_pa: float) -> float:
    """Convert pitot impact pressure (Pa) to calibrated airspeed (m/s) via Saint-Venant."""
    dp = _require_finite(dp_pa, "dp_pa")
    if dp <= 0.0:
        return 0.0
    exp = (GAMMA_AIR - 1.0) / GAMMA_AIR
    term = (dp / ISA_SEA_LEVEL_PRESSURE_PA + 1.0) ** exp - 1.0
    return ISA_SPEED_OF_SOUND_MPS * math.sqrt((2.0 / (GAMMA_AIR - 1.0)) * term)


def cas_to_dp(cas_mps: float) -> float:
    """Convert calibrated airspeed (m/s) to pitot impact pressure (Pa)."""
    cas = _require_finite(cas_mps, "cas_mps")
    if cas < 0.0:
        raise ValueError("cas_mps must be non-negative")
    mach_sl = cas / ISA_SPEED_OF_SOUND_MPS
    exp = GAMMA_AIR / (GAMMA_AIR - 1.0)
    return ISA_SEA_LEVEL_PRESSURE_PA * ((1.0 + 0.5 * (GAMMA_AIR - 1.0) * mach_sl * mach_sl) ** exp - 1.0)


def ias_to_cas(
    ias_mps: float,
    position_scale: float = 1.0,
    position_offset_mps: float = 0.0,
) -> float:
    """Apply position-error calibration to convert IAS (m/s) to CAS (m/s)."""
    ias = _require_finite(ias_mps, "ias_mps")
    if ias < 0.0:
        raise ValueError("ias_mps must be non-negative")
    scale = _require_positive(position_scale, "position_scale")
    offset = _require_finite(position_offset_mps, "position_offset_mps")
    return 0.0 if ias == 0.0 else max(0.0, ias * scale + offset)


def cas_to_ias(
    cas_mps: float,
    position_scale: float = 1.0,
    position_offset_mps: float = 0.0,
) -> float:
    """Invert position-error calibration to convert CAS (m/s) to IAS (m/s)."""
    cas = _require_finite(cas_mps, "cas_mps")
    if cas < 0.0:
        raise ValueError("cas_mps must be non-negative")
    scale = _require_positive(position_scale, "position_scale")
    offset = _require_finite(position_offset_mps, "position_offset_mps")
    return 0.0 if cas == 0.0 else max(0.0, (cas - offset) / scale)


def eas_to_tas(eas_mps: float, air_density_kg_m3: float) -> float:
    """Convert equivalent airspeed (m/s) to true airspeed (m/s) via density ratio."""
    eas = _require_finite(eas_mps, "eas_mps")
    if eas < 0.0:
        raise ValueError("eas_mps must be non-negative")
    rho = _require_positive(air_density_kg_m3, "air_density_kg_m3")
    return eas * math.sqrt(ISA_SEA_LEVEL_DENSITY_KG_M3 / rho)


def tas_to_eas(tas_mps: float, air_density_kg_m3: float) -> float:
    """Convert true airspeed (m/s) to equivalent airspeed (m/s) via density ratio."""
    tas = _require_finite(tas_mps, "tas_mps")
    if tas < 0.0:
        raise ValueError("tas_mps must be non-negative")
    rho = _require_positive(air_density_kg_m3, "air_density_kg_m3")
    return tas * math.sqrt(rho / ISA_SEA_LEVEL_DENSITY_KG_M3)


def dp_to_tas(
    dp_pa: float,
    static_pressure_pa: float = ISA_SEA_LEVEL_PRESSURE_PA,
    temp_c: float = 15.0,
) -> float:
    """Convert impact pressure (Pa) to true airspeed (m/s) via isentropic flow."""
    dp = _require_finite(dp_pa, "dp_pa")
    pressure = _require_positive(static_pressure_pa, "static_pressure_pa")
    a = speed_of_sound(temp_c)
    if dp <= 0.0:
        return 0.0
    exp = (GAMMA_AIR - 1.0) / GAMMA_AIR
    mach_sq = (2.0 / (GAMMA_AIR - 1.0)) * ((dp / pressure + 1.0) ** exp - 1.0)
    return a * math.sqrt(mach_sq)


def tas_to_dp(
    tas_mps: float,
    static_pressure_pa: float = ISA_SEA_LEVEL_PRESSURE_PA,
    temp_c: float = 15.0,
) -> float:
    """Convert true airspeed (m/s) to pitot impact pressure (Pa)."""
    tas = _require_finite(tas_mps, "tas_mps")
    if tas < 0.0:
        raise ValueError("tas_mps must be non-negative")
    pressure = _require_positive(static_pressure_pa, "static_pressure_pa")
    mach = tas / speed_of_sound(temp_c)
    exp = GAMMA_AIR / (GAMMA_AIR - 1.0)
    return pressure * ((1.0 + 0.5 * (GAMMA_AIR - 1.0) * mach * mach) ** exp - 1.0)


def cas_to_tas(
    cas_mps: float,
    static_pressure_pa: float = ISA_SEA_LEVEL_PRESSURE_PA,
    temp_c: float = 15.0,
) -> float:
    """Convert calibrated airspeed (m/s) to true airspeed (m/s)."""
    return dp_to_tas(cas_to_dp(cas_mps), static_pressure_pa, temp_c)


def tas_to_cas(
    tas_mps: float,
    static_pressure_pa: float = ISA_SEA_LEVEL_PRESSURE_PA,
    temp_c: float = 15.0,
) -> float:
    """Convert true airspeed (m/s) to calibrated airspeed (m/s)."""
    return dp_to_cas(tas_to_dp(tas_mps, static_pressure_pa, temp_c))


def _broadcast_series(value: float | Sequence[float], count: int, name: str) -> list[float]:
    if isinstance(value, (int, float)):
        return [_require_finite(float(value), name)] * count
    items = [_require_finite(float(v), name) for v in value]
    if len(items) != count:
        raise ValueError(f"{name} length {len(items)} must match sample count {count}")
    return items


def estimate_zero_offset(
    static_dp_samples_pa: Sequence[float],
    trim_fraction: float = 0.1,
) -> float:
    """Estimate pitot zero-flow pressure offset (Pa) via trimmed mean."""
    vals = sorted(_require_finite(float(v), "static_dp_samples_pa") for v in static_dp_samples_pa)
    if not vals:
        raise ValueError("static_dp_samples_pa must not be empty")
    frac = _require_finite(trim_fraction, "trim_fraction")
    if not (0.0 <= frac < 0.5):
        raise ValueError("trim_fraction must be in [0.0, 0.5)")
    trim = min(int(len(vals) * frac), (len(vals) - 1) // 2)
    core = vals[trim : len(vals) - trim] if trim > 0 else vals
    mean = sum(core) / len(core)
    if min(core) == max(core):
        mean = min(core)
    return mean


def _fit_dp_linear(
    raw: list[float],
    q_ref: list[float],
    fixed_zero_offset_pa: float | None,
) -> tuple[float, float]:
    if fixed_zero_offset_pa is not None:
        z0 = _require_finite(fixed_zero_offset_pa, "fixed_zero_offset_pa")
        dx = [r - z0 for r in raw]
        denom = sum(x * x for x in dx)
        if denom <= 1e-12:
            raise ValueError("degenerate raw_dp_pa samples for scale fit")
        scale = sum(x * y for x, y in zip(dx, q_ref)) / denom
        if scale <= 0.0:
            raise ValueError("estimated scale_factor must be positive")
        return scale, z0
    if len(raw) < 2:
        raise ValueError("at least 2 samples required to estimate scale and offset")
    mx = sum(raw) / len(raw)
    my = sum(q_ref) / len(q_ref)
    sxx = sum((x - mx) ** 2 for x in raw)
    if sxx <= 1e-12:
        raise ValueError("degenerate raw_dp_pa samples for OLS fit")
    scale = sum((x - mx) * (y - my) for x, y in zip(raw, q_ref)) / sxx
    if scale <= 0.0:
        raise ValueError("estimated scale_factor must be positive")
    return scale, -(my - scale * mx) / scale


def estimate_scale_and_offset(
    raw_dp_pa: Sequence[float],
    reference_tas_mps: Sequence[float],
    static_pressure_pa: float | Sequence[float] = ISA_SEA_LEVEL_PRESSURE_PA,
    temp_c: float | Sequence[float] = 15.0,
    fixed_zero_offset_pa: float | None = None,
) -> PitotCalEstimate:
    """Estimate pitot scale factor and zero offset from reference TAS samples."""
    raw = [_require_finite(float(v), "raw_dp_pa") for v in raw_dp_pa]
    tas_ref = [_require_finite(float(v), "reference_tas_mps") for v in reference_tas_mps]
    if not raw or len(raw) != len(tas_ref):
        raise ValueError("raw_dp_pa and reference_tas_mps must be non-empty and equal length")
    ps = _broadcast_series(static_pressure_pa, len(raw), "static_pressure_pa")
    ts = _broadcast_series(temp_c, len(raw), "temp_c")
    q_ref = [tas_to_dp(v, p, t) for v, p, t in zip(tas_ref, ps, ts)]
    scale, zero_offset = _fit_dp_linear(raw, q_ref, fixed_zero_offset_pa)
    params = PitotCalParams(scale_factor=scale, zero_offset_pa=zero_offset)
    pred_dp = [params.apply_dp(r) for r in raw]
    pred_tas = [dp_to_tas(d, p, t) for d, p, t in zip(pred_dp, ps, ts)]
    ss_res = sum((a - b) ** 2 for a, b in zip(pred_dp, q_ref))
    mq = sum(q_ref) / len(q_ref)
    ss_tot = sum((y - mq) ** 2 for y in q_ref)
    if 0.0 < ss_tot <= 1e-12:
        raise ValueError("reference variance must exceed 1e-12")
    r2 = (1.0 if ss_res <= 1e-12 else 0.0) if ss_tot <= 1e-12 else 1.0 - ss_res / ss_tot
    rmse_dp = math.sqrt(ss_res / len(raw))
    rmse_tas = math.sqrt(sum((a - b) ** 2 for a, b in zip(pred_tas, tas_ref)) / len(raw))
    return PitotCalEstimate(params=params, sample_count=len(raw), rmse_dp_pa=rmse_dp, rmse_tas_mps=rmse_tas, r_squared=r2)


class AirspeedCalibrator:
    """Stateful pitot-static calibrator converting raw pressure to IAS/CAS/EAS/TAS."""

    def __init__(self, params: PitotCalParams | None = None, ema_alpha: float = 1.0) -> None:
        alpha = _require_finite(ema_alpha, "ema_alpha")
        if not (0.0 < alpha <= 1.0):
            raise ValueError("ema_alpha must be in (0, 1]")
        self.params = params or PitotCalParams()
        self.ema_alpha = alpha
        self._filtered_dp_pa: float | None = None

    def update_params(self, params: PitotCalParams) -> None:
        """Replace active pitot-static calibration parameters."""
        self.params = params

    def reset(self) -> None:
        """Reset internal differential-pressure filter state."""
        self._filtered_dp_pa = None

    def convert(
        self,
        raw_dp_pa: float,
        static_pressure_pa: float = ISA_SEA_LEVEL_PRESSURE_PA,
        temp_c: float = 15.0,
    ) -> AirspeedSample:
        """Calibrate raw differential pressure and compute IAS, CAS, EAS, TAS, and Mach."""
        dp_cal = self.params.apply_dp(raw_dp_pa)
        if self._filtered_dp_pa is None or self.ema_alpha == 1.0:
            self._filtered_dp_pa = dp_cal
        else:
            previous = self._filtered_dp_pa
            if dp_cal == previous:
                self._filtered_dp_pa = dp_cal
            else:
                self._filtered_dp_pa = self.ema_alpha * dp_cal + (1.0 - self.ema_alpha) * previous
        dp = self._filtered_dp_pa
        ias = dp_to_ias(dp)
        cas = ias_to_cas(dp_to_cas(dp), self.params.position_scale, self.params.position_offset_mps)
        tas = cas_to_tas(cas, static_pressure_pa, temp_c)
        rho = air_density_from_pressure_temp(static_pressure_pa, temp_c)
        return AirspeedSample(
            ias_mps=ias, cas_mps=cas, tas_mps=tas, eas_mps=tas_to_eas(tas, rho),
            mach=tas / speed_of_sound(temp_c), calibrated_dp_pa=dp, air_density_kg_m3=rho,
        )

    def convert_at_altitude(
        self, raw_dp_pa: float, altitude_m: float, temp_offset_c: float = 0.0
    ) -> AirspeedSample:
        """Calibrate raw differential pressure using ISA atmospheric conditions at altitude_m."""
        pressure_pa, temp_c = isa_pressure_temp(altitude_m, temp_offset_c)
        return self.convert(raw_dp_pa, static_pressure_pa=pressure_pa, temp_c=temp_c)
