"""3D relative-velocity RF Doppler frequency-shift and carrier pre-compensation."""

from dataclasses import dataclass
import math
from typing import Sequence

SPEED_OF_LIGHT_MPS: float = 299_792_458.0


@dataclass(frozen=True)
class DopplerResult:
    radial_velocity_mps: float
    doppler_shift_hz: float
    received_freq_hz: float
    precomp_tx_freq_hz: float


def _validate_vec3(v: Sequence[float], name: str) -> tuple[float, float, float]:
    if len(v) != 3 or not all(math.isfinite(x) for x in v):
        raise ValueError(f"{name} must be a finite 3D vector")
    return float(v[0]), float(v[1]), float(v[2])


def compute_doppler_shift(
    tx_pos: Sequence[float],
    tx_vel: Sequence[float],
    rx_pos: Sequence[float],
    rx_vel: Sequence[float],
    carrier_hz: float,
) -> DopplerResult:
    tx_p = _validate_vec3(tx_pos, "tx_pos")
    tx_v = _validate_vec3(tx_vel, "tx_vel")
    rx_p = _validate_vec3(rx_pos, "rx_pos")
    rx_v = _validate_vec3(rx_vel, "rx_vel")
    if not math.isfinite(carrier_hz) or carrier_hz <= 0.0:
        raise ValueError("carrier_hz must be finite and positive")

    dx, dy, dz = rx_p[0] - tx_p[0], rx_p[1] - tx_p[1], rx_p[2] - tx_p[2]
    dist_sq = dx * dx + dy * dy + dz * dz
    if dist_sq <= 1e-24:
        raise ValueError("tx_pos and rx_pos must not coincide")

    dist = math.sqrt(dist_sq)
    ux, uy, uz = dx / dist, dy / dist, dz / dist
    rvx, rvy, rvz = rx_v[0] - tx_v[0], rx_v[1] - tx_v[1], rx_v[2] - tx_v[2]
    closing_vel = -(rvx * ux + rvy * uy + rvz * uz)
    shift = carrier_hz * (closing_vel / SPEED_OF_LIGHT_MPS)
    return DopplerResult(
        radial_velocity_mps=closing_vel,
        doppler_shift_hz=shift,
        received_freq_hz=carrier_hz + shift,
        precomp_tx_freq_hz=carrier_hz - shift,
    )
