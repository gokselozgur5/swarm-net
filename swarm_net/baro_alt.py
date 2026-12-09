"""Barometric altitude estimation and QNH/temperature-compensated variometer."""

from dataclasses import dataclass
import math

ISA_SEA_LEVEL_HPA = 1013.25
ISA_TEMP_KELVIN = 288.15
LAPSE_RATE_K_PER_M = 0.0065
HYPSOMETRIC_EXPONENT = 0.1902632365084836


@dataclass(frozen=True)
class BaroConfig:
    """Configuration for barometric altitude and variometer filtering."""

    qnh_hpa: float = ISA_SEA_LEVEL_HPA
    vario_alpha: float = 0.25

    def __post_init__(self) -> None:
        if not math.isfinite(self.qnh_hpa) or self.qnh_hpa <= 0.0:
            raise ValueError("QNH must be finite and positive")
        if not math.isfinite(self.vario_alpha) or not (0.0 < self.vario_alpha <= 1.0):
            raise ValueError("vario_alpha must be finite and in (0.0, 1.0]")


@dataclass(frozen=True)
class BaroReading:
    """Processed barometric altitude and vertical speed sample."""

    altitude_m: float
    vertical_speed_mps: float
    pressure_hpa: float
    temp_c: float


def pressure_to_altitude(
    pressure_hpa: float,
    qnh_hpa: float = ISA_SEA_LEVEL_HPA,
    temp_c: float = 15.0,
) -> float:
    """Convert static pressure (hPa) to QNH and temperature-compensated altitude (m)."""
    if (
        not math.isfinite(pressure_hpa)
        or pressure_hpa <= 0.0
        or not math.isfinite(qnh_hpa)
        or qnh_hpa <= 0.0
    ):
        raise ValueError("Pressure and QNH must be finite and positive")
    temp_k = temp_c + 273.15
    if not math.isfinite(temp_k) or temp_k <= 0.0:
        raise ValueError("Temperature must be finite and above absolute zero")
    ratio = qnh_hpa / pressure_hpa
    return (temp_k / LAPSE_RATE_K_PER_M) * (ratio**HYPSOMETRIC_EXPONENT - 1.0)


class Variometer:
    """QNH and temperature-compensated barometric variometer."""

    def __init__(self, config: BaroConfig | None = None) -> None:
        self.config = config or BaroConfig()
        self._last_alt_m: float | None = None
        self._last_pressure_hpa: float | None = None
        self._last_temp_c: float | None = None
        self._filtered_vs_mps: float = 0.0

    def set_qnh(self, qnh_hpa: float) -> None:
        """Update sea-level QNH reference pressure in hPa."""
        if not math.isfinite(qnh_hpa) or qnh_hpa <= 0.0:
            raise ValueError("QNH must be finite and positive")
        self.config = BaroConfig(qnh_hpa=qnh_hpa, vario_alpha=self.config.vario_alpha)
        if self._last_pressure_hpa is not None and self._last_temp_c is not None:
            self._last_alt_m = pressure_to_altitude(
                self._last_pressure_hpa, qnh_hpa, self._last_temp_c
            )

    def reset(self) -> None:
        """Reset variometer filter state."""
        self._last_alt_m = None
        self._last_pressure_hpa = None
        self._last_temp_c = None
        self._filtered_vs_mps = 0.0

    def update(self, pressure_hpa: float, temp_c: float, dt_s: float) -> BaroReading:
        """Compute altitude and filtered vertical speed from a new pressure sample."""
        if not math.isfinite(dt_s) or dt_s <= 0.0:
            raise ValueError("dt_s must be finite and positive")
        alt_m = pressure_to_altitude(pressure_hpa, self.config.qnh_hpa, temp_c)
        if self._last_alt_m is None:
            self._last_alt_m = alt_m
            self._filtered_vs_mps = 0.0
        else:
            raw_vs = (alt_m - self._last_alt_m) / dt_s
            alpha = self.config.vario_alpha
            self._filtered_vs_mps = alpha * raw_vs + (1.0 - alpha) * self._filtered_vs_mps
            self._last_alt_m = alt_m
        self._last_pressure_hpa = pressure_hpa
        self._last_temp_c = temp_c
        return BaroReading(
            altitude_m=alt_m,
            vertical_speed_mps=self._filtered_vs_mps,
            pressure_hpa=pressure_hpa,
            temp_c=temp_c,
        )
