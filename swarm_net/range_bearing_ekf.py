"""2D landmark range-bearing Extended Kalman Filter (EKF) measurement update."""

from dataclasses import dataclass
import math
from typing import Tuple

Cov2x2 = Tuple[Tuple[float, float], Tuple[float, float]]


@dataclass(frozen=True)
class EkfState2D:
    """2D state [x, y] and its 2x2 covariance matrix."""

    x: float
    y: float
    cov: Cov2x2


@dataclass(frozen=True)
class RangeBearingMeas:
    """Range-bearing measurement relative to a known 2D landmark."""

    landmark_x: float
    landmark_y: float
    range: float
    bearing_rad: float
    var_range: float
    var_bearing: float


def wrap_angle(angle: float) -> float:
    """Wrap an angle in radians into (-pi, pi]."""
    if not math.isfinite(angle):
        raise ValueError("angle must be finite")
    if -math.pi < angle <= math.pi:
        return angle
    wrapped = (angle + math.pi) % (2.0 * math.pi) - math.pi
    return wrapped + 2.0 * math.pi if wrapped <= -math.pi else wrapped


def update_range_bearing(state: EkfState2D, meas: RangeBearingMeas) -> EkfState2D:
    """Perform one 2D range-bearing EKF measurement update around state."""
    vals = (
        state.x, state.y, state.cov[0][0], state.cov[0][1], state.cov[1][0], state.cov[1][1],
        meas.landmark_x, meas.landmark_y, meas.range, meas.bearing_rad, meas.var_range, meas.var_bearing,
    )
    if not all(math.isfinite(v) for v in vals):
        raise ValueError("Non-finite input in range_bearing_ekf")
    if meas.var_range <= 0.0 or meas.var_bearing <= 0.0:
        raise ValueError("Variances must be strictly positive")
    if meas.range <= 0.0:
        raise ValueError("Measured range must be strictly positive")

    dx, dy = meas.landmark_x - state.x, meas.landmark_y - state.y
    r2 = dx * dx + dy * dy
    r = math.sqrt(r2)
    if r <= 1e-9:
        raise ValueError("Zero range between state and landmark")

    h = ((-dx / r, -dy / r), (dy / r2, -dx / r2))
    y = (meas.range - r, wrap_angle(meas.bearing_rad - math.atan2(dy, dx)))
    p = state.cov
    hp00 = h[0][0] * p[0][0] + h[0][1] * p[1][0]
    hp01 = h[0][0] * p[0][1] + h[0][1] * p[1][1]
    hp10 = h[1][0] * p[0][0] + h[1][1] * p[1][0]
    hp11 = h[1][0] * p[0][1] + h[1][1] * p[1][1]

    s00 = hp00 * h[0][0] + hp01 * h[0][1] + meas.var_range
    s01 = hp00 * h[1][0] + hp01 * h[1][1]
    s11 = hp10 * h[1][0] + hp11 * h[1][1] + meas.var_bearing
    det = s00 * s11 - s01 * s01
    if abs(det) <= 1e-15:
        raise ValueError("Singular innovation covariance")
    inv = ((s11 / det, -s01 / det), (-s01 / det, s00 / det))

    k00 = hp00 * inv[0][0] + hp10 * inv[1][0]
    k01 = hp00 * inv[0][1] + hp10 * inv[1][1]
    k10 = hp01 * inv[0][0] + hp11 * inv[1][0]
    k11 = hp01 * inv[0][1] + hp11 * inv[1][1]
    cov = (
        (p[0][0] - (k00 * hp00 + k01 * hp10), p[0][1] - (k00 * hp01 + k01 * hp11)),
        (p[1][0] - (k10 * hp00 + k11 * hp10), p[1][1] - (k10 * hp01 + k11 * hp11)),
    )
    return EkfState2D(x=state.x + k00 * y[0] + k01 * y[1], y=state.y + k10 * y[0] + k11 * y[1], cov=cov)
