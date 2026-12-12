"""GPS-denied optical flow velocity and drift estimator."""

from __future__ import annotations

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class OpticalFlowSample:
    """Single optical flow sensor reading with body rates and range."""

    flow_x_rad_s: float
    flow_y_rad_s: float
    gyro_x_rad_s: float = 0.0
    gyro_y_rad_s: float = 0.0
    altitude_m: float = 1.0
    quality: float = 1.0
    dt_s: float = 0.02


@dataclass(frozen=True)
class FlowEstimate:
    """Estimated body/world velocity and accumulated drift."""

    vx_m_s: float
    vy_m_s: float
    pos_x_m: float
    pos_y_m: float
    drift_radius_m: float
    valid: bool


def compensate_gyro(
    flow_x_rad_s: float,
    flow_y_rad_s: float,
    gyro_x_rad_s: float,
    gyro_y_rad_s: float,
) -> tuple[float, float]:
    """Remove rotational body-rate contribution from optical flow."""
    return (flow_x_rad_s - gyro_y_rad_s, flow_y_rad_s + gyro_x_rad_s)


def estimate_velocity(sample: OpticalFlowSample) -> tuple[float, float]:
    """Convert compensated angular flow and altitude into m/s velocity."""
    if not math.isfinite(sample.altitude_m):
        raise ValueError("altitude_m must be finite")
    if sample.altitude_m < 0.0:
        raise ValueError("altitude_m must be non-negative")
    if math.isnan(sample.flow_x_rad_s):
        raise ValueError("flow_x_rad_s must be finite")
    if sample.flow_x_rad_s == float("inf"):
        raise ValueError("flow_x_rad_s must be finite")
    if sample.flow_x_rad_s == float("-inf"):
        raise ValueError("flow_x_rad_s must be finite")
    if math.isnan(sample.flow_y_rad_s):
        raise ValueError("flow_y_rad_s must be finite")
    if sample.flow_y_rad_s == float("inf"):
        raise ValueError("flow_y_rad_s must be finite")
    if sample.flow_y_rad_s == float("-inf"):
        raise ValueError("flow_y_rad_s must be finite")
    if math.isnan(sample.gyro_y_rad_s):
        raise ValueError("gyro_y_rad_s must be finite")
    if sample.gyro_y_rad_s == float("inf"):
        raise ValueError("gyro_y_rad_s must be finite")
    if sample.gyro_y_rad_s == float("-inf"):
        raise ValueError("gyro_y_rad_s must be finite")
    if math.isnan(sample.gyro_x_rad_s):
        raise ValueError("gyro_x_rad_s must be finite")
    if sample.gyro_x_rad_s == float("inf"):
        raise ValueError("gyro_x_rad_s must be finite")
    if sample.gyro_x_rad_s == float("-inf"):
        raise ValueError("gyro_x_rad_s must be finite")
    alt = max(0.0, sample.altitude_m)
    comp_x, comp_y = compensate_gyro(
        sample.flow_x_rad_s,
        sample.flow_y_rad_s,
        sample.gyro_x_rad_s,
        sample.gyro_y_rad_s,
    )
    return (comp_x * alt, comp_y * alt)


class OpticalFlowEstimator:
    """Dead-reckoning velocity and drift estimator from optical flow."""

    def __init__(
        self,
        min_quality: float = 0.5,
        drift_rate_m_s: float = 0.02,
    ) -> None:
        self.min_quality = min_quality
        self.drift_rate_m_s = drift_rate_m_s
        self.pos_x_m = 0.0
        self.pos_y_m = 0.0
        self.drift_radius_m = 0.0

    def update(self, sample: OpticalFlowSample) -> FlowEstimate:
        """Integrate one optical flow sample if quality meets threshold."""
        if not all(
            math.isfinite(v)
            for v in (
                sample.flow_x_rad_s,
                sample.flow_y_rad_s,
                sample.gyro_x_rad_s,
                sample.gyro_y_rad_s,
                sample.altitude_m,
                sample.quality,
                sample.dt_s,
            )
        ):
            return FlowEstimate(0.0, 0.0, self.pos_x_m, self.pos_y_m, self.drift_radius_m, False)
        if not math.isfinite(self.min_quality):
            raise ValueError("min_quality must be finite")
        if self.min_quality < 0.0:
            raise ValueError("min_quality must be non-negative")
        if not math.isfinite(self.drift_rate_m_s):
            raise ValueError("drift_rate_m_s must be finite")
        if self.drift_rate_m_s < 0.0:
            raise ValueError("drift_rate_m_s must be non-negative")
        if sample.quality < self.min_quality or sample.dt_s <= 0.0:
            return FlowEstimate(0.0, 0.0, self.pos_x_m, self.pos_y_m, self.drift_radius_m, False)
        vx, vy = estimate_velocity(sample)
        self.pos_x_m += vx * sample.dt_s
        self.pos_y_m += vy * sample.dt_s
        speed = math.hypot(vx, vy)
        self.drift_radius_m += (self.drift_rate_m_s + 0.01 * speed) * sample.dt_s
        return FlowEstimate(vx, vy, self.pos_x_m, self.pos_y_m, self.drift_radius_m, True)

    def reset(self) -> None:
        """Reset accumulated position and drift radius."""
        self.pos_x_m = 0.0
        self.pos_y_m = 0.0
        self.drift_radius_m = 0.0
