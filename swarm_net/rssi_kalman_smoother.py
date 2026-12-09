"""1D Kalman filter for noisy RF RSSI smoothing and fade-margin alerting."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class RssiKalmanConfig:
    process_noise: float
    measurement_noise: float
    initial_estimate_dbm: float
    initial_variance: float
    fade_margin_threshold_dbm: float


@dataclass(frozen=True)
class RssiEstimate:
    rssi_dbm: float
    variance: float
    fade_alert: bool


class RssiKalmanSmoother:
    def __init__(self, config: RssiKalmanConfig) -> None:
        values = (
            config.process_noise,
            config.measurement_noise,
            config.initial_estimate_dbm,
            config.initial_variance,
            config.fade_margin_threshold_dbm,
        )
        if not all(math.isfinite(v) for v in values):
            raise ValueError("Configuration values must be finite")
        if config.process_noise < 0.0 or config.measurement_noise <= 0.0 or config.initial_variance < 0.0:
            raise ValueError("Variances must be non-negative and measurement_noise positive")
        self._config = config
        self._estimate_dbm = config.initial_estimate_dbm
        self._variance = config.initial_variance

    def update(self, measurement_dbm: float) -> RssiEstimate:
        if not math.isfinite(measurement_dbm):
            raise ValueError("Measurement must be finite")
        predicted_variance = self._variance + self._config.process_noise
        kalman_gain = predicted_variance / (predicted_variance + self._config.measurement_noise)
        self._estimate_dbm += kalman_gain * (measurement_dbm - self._estimate_dbm)
        self._variance = (1.0 - kalman_gain) * predicted_variance
        return self.current()

    def current(self) -> RssiEstimate:
        return RssiEstimate(
            rssi_dbm=self._estimate_dbm,
            variance=self._variance,
            fade_alert=self._estimate_dbm < self._config.fade_margin_threshold_dbm,
        )
