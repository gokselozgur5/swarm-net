"""Monotonic 1D piecewise-linear lookup table interpolator."""

from bisect import bisect_right
from enum import Enum
import math
from typing import Sequence, Tuple


class BoundaryMode(Enum):
    CLAMP = "clamp"
    EXTRAPOLATE = "extrapolate"


class PiecewiseLinearLut:
    def __init__(self, points: Sequence[Tuple[float, float]], mode: BoundaryMode = BoundaryMode.CLAMP) -> None:
        if len(points) < 2:
            raise ValueError("at least 2 points are required")
        self._xs: list[float] = []
        self._ys: list[float] = []
        for i, (x, y) in enumerate(points):
            if not (math.isfinite(x) and math.isfinite(y)):
                raise ValueError("points must contain finite values")
            if i > 0 and x <= self._xs[i - 1]:
                raise ValueError("x values must be strictly increasing")
            self._xs.append(float(x))
            self._ys.append(float(y))
        self._mode = mode

    def lookup(self, x: float) -> float:
        if not math.isfinite(x):
            raise ValueError("query x must be finite")
        return self._eval_segment(self._xs, self._ys, x)

    def inverse_lookup(self, y: float) -> float:
        if not math.isfinite(y):
            raise ValueError("query y must be finite")
        for i in range(1, len(self._ys)):
            if self._ys[i] <= self._ys[i - 1]:
                raise ValueError("y values must be strictly increasing for inverse lookup")
        return self._eval_segment(self._ys, self._xs, y)

    def _eval_segment(self, keys: list[float], vals: list[float], q: float) -> float:
        if q <= keys[0]:
            return vals[0] if self._mode is BoundaryMode.CLAMP else self._lerp(keys[0], vals[0], keys[1], vals[1], q)
        if q >= keys[-1]:
            return vals[-1] if self._mode is BoundaryMode.CLAMP else self._lerp(keys[-2], vals[-2], keys[-1], vals[-1], q)
        idx = max(0, bisect_right(keys, q) - 1)
        return self._lerp(keys[idx], vals[idx], keys[idx + 1], vals[idx + 1], q)

    @staticmethod
    def _lerp(x0: float, y0: float, x1: float, y1: float, x: float) -> float:
        return y0 + (x - x0) * (y1 - y0) / (x1 - x0)
