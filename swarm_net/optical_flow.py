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
    alt = max(0.0, sample.altitude_m)
    comp_x, comp_y = compensate_gyro(
        sample.flow_x_rad_s,
        sample.flow_y_rad_s,
        sample.gyro_x_rad_s,
        sample.gyro_y_rad_s,
    )
    return (comp_x * alt, comp_y * alt)
