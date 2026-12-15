"""5-point and 7-point quadratic Savitzky-Golay smoothing and 1st-derivative FIR filter."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence

_SG5_SMOOTH = (-3.0 / 35.0, 12.0 / 35.0, 17.0 / 35.0, 12.0 / 35.0, -3.0 / 35.0)
_SG5_DERIV = (-0.2, -0.1, 0.0, 0.1, 0.2)
_SG7_SMOOTH = (-2.0 / 21.0, 3.0 / 21.0, 6.0 / 21.0, 7.0 / 21.0, 6.0 / 21.0, 3.0 / 21.0, -2.0 / 21.0)
_SG7_DERIV = (-3.0 / 28.0, -2.0 / 28.0, -1.0 / 28.0, 0.0, 1.0 / 28.0, 2.0 / 28.0, 3.0 / 28.0)


@dataclass(frozen=True)
class SavgolResult:
    """Smoothed signal and first-derivative estimate."""

    smoothed: list[float]
    derivative: list[float]


def savitzky_golay_smooth(samples: Sequence[float], window: int = 5, dt: float = 1.0) -> SavgolResult:
    """Apply 5-point or 7-point quadratic Savitzky-Golay smoothing and 1st-derivative FIR filtering."""
    if window not in (5, 7):
        raise ValueError(f"window must be 5 or 7, got {window}")
    if not math.isfinite(dt) or dt <= 0.0:
        raise ValueError(f"dt must be finite and > 0, got {dt}")
    vals = [float(x) for x in samples]
    if any(not math.isfinite(x) for x in vals):
        raise ValueError("samples must contain only finite values")
    n = len(vals)
    if n == 0:
        return SavgolResult(smoothed=[], derivative=[])
    smooth_k, deriv_k, half = (_SG5_SMOOTH, _SG5_DERIV, 2) if window == 5 else (_SG7_SMOOTH, _SG7_DERIV, 3)
    smoothed: list[float] = []
    derivative: list[float] = []
    for i in range(n):
        window_vals: list[float] = []
        for offset in range(-half, half + 1):
            idx = min(max(i + offset, 0), n - 1)
            window_vals.append(vals[idx])
        flat_v = window_vals[0]
        if all(v == flat_v for v in window_vals):
            smoothed.append(flat_v)
            derivative.append(0.0)
            continue
        s_acc = 0.0
        d_acc = 0.0
        for k_idx, offset in enumerate(range(-half, half + 1)):
            idx = min(max(i + offset, 0), n - 1)
            s_acc += smooth_k[k_idx] * vals[idx]
            d_acc += deriv_k[k_idx] * vals[idx]
        smoothed.append(s_acc)
        derivative.append(d_acc / dt)
    return SavgolResult(smoothed=smoothed, derivative=derivative)
