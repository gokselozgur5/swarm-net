"""ESC MOSFET junction temperature estimator and current-throttle limiter."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class EscThermalConfig:
    r_ds_on_ohm: float
    r_th_ja_c_per_w: float
    c_th_j_per_c: float
    t_derate_start_c: float
    t_cutoff_c: float
    t_recover_c: float
    max_current_a: float


class EscThermalLimiter:
    """Estimates MOSFET junction temperature and computes current limits."""

    def __init__(self, config: EscThermalConfig, ambient_temp_c: float) -> None:
        pos = (config.r_ds_on_ohm, config.r_th_ja_c_per_w, config.c_th_j_per_c, config.max_current_a)
        if any(not math.isfinite(v) or v <= 0.0 for v in pos) or not math.isfinite(ambient_temp_c):
            raise ValueError("Thermal parameters must be finite and positive")
        thresh = (config.t_derate_start_c, config.t_cutoff_c, config.t_recover_c)
        if any(not math.isfinite(v) for v in thresh) or config.t_recover_c >= config.t_cutoff_c or config.t_derate_start_c >= config.t_cutoff_c:
            raise ValueError("Invalid thermal threshold ordering")
        self._config = config
        self._junction_temp_c = ambient_temp_c
        self._cutoff_active = ambient_temp_c >= config.t_cutoff_c

    def step(self, phase_current_a: float, ambient_temp_c: float, dt_s: float) -> float:
        if not math.isfinite(phase_current_a) or not math.isfinite(ambient_temp_c) or not math.isfinite(dt_s) or dt_s <= 0.0:
            raise ValueError("Step inputs must be finite and dt_s must be positive")
        p_loss = phase_current_a * phase_current_a * self._config.r_ds_on_ohm
        p_diss = (self._junction_temp_c - ambient_temp_c) / self._config.r_th_ja_c_per_w
        self._junction_temp_c += ((p_loss - p_diss) / self._config.c_th_j_per_c) * dt_s
        if self._junction_temp_c >= self._config.t_cutoff_c:
            self._cutoff_active = True
        elif self._cutoff_active and self._junction_temp_c <= self._config.t_recover_c:
            self._cutoff_active = False
        return self.current_limit_a()

    def current_limit_a(self) -> float:
        if self._cutoff_active:
            return 0.0
        if self._junction_temp_c <= self._config.t_derate_start_c:
            return self._config.max_current_a
        span = self._config.t_cutoff_c - self._config.t_derate_start_c
        ratio = max(0.0, min(1.0, (self._config.t_cutoff_c - self._junction_temp_c) / span))
        return self._config.max_current_a * ratio

    @property
    def junction_temp_c(self) -> float:
        return self._junction_temp_c

    @property
    def is_cutoff_active(self) -> bool:
        return self._cutoff_active
