"""Bilinear lat/lon magnetic declination lookup grid and heading converter."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence


def wrap_heading_deg(deg: float) -> float:
    """Wrap an angle in degrees into [0.0, 360.0)."""
    if not math.isfinite(deg):
        raise ValueError("heading must be finite")
    wrapped = deg % 360.0
    return 0.0 if wrapped >= 360.0 else wrapped


@dataclass(frozen=True)
class MagDeclinationGrid:
    """Uniformly spaced lat/lon grid of magnetic declination (deg, east positive)."""

    min_lat: float
    min_lon: float
    lat_step: float
    lon_step: float
    rows: int
    cols: int
    values: tuple[float, ...]

    def __post_init__(self) -> None:
        if self.rows < 2 or self.cols < 2 or len(self.values) != self.rows * self.cols:
            raise ValueError("invalid grid dimensions")
        if not all(math.isfinite(v) for v in (self.min_lat, self.min_lon, self.lat_step, self.lon_step)):
            raise ValueError("non-finite grid parameter")
        if not all(math.isfinite(v) for v in self.values):
            raise ValueError("non-finite declination value")
        if self.lat_step <= 0.0 or self.lon_step <= 0.0:
            raise ValueError("grid step must be positive")

    @classmethod
    def from_sequence(
        cls, min_lat: float, min_lon: float, lat_step: float, lon_step: float,
        rows: int, cols: int, values: Sequence[float],
    ) -> MagDeclinationGrid:
        return cls(min_lat, min_lon, lat_step, lon_step, rows, cols, tuple(float(v) for v in values))

    def lookup(self, lat: float, lon: float) -> float:
        """Bilinearly interpolate magnetic declination (degrees) at (lat, lon)."""
        if not (math.isfinite(lat) and math.isfinite(lon)):
            raise ValueError("coordinates must be finite")
        max_lat = self.min_lat + self.lat_step * (self.rows - 1)
        max_lon = self.min_lon + self.lon_step * (self.cols - 1)
        if lat < self.min_lat or lat > max_lat or lon < self.min_lon or lon > max_lon:
            raise ValueError("coordinate out of grid bounds")
        fy = (lat - self.min_lat) / self.lat_step
        fx = (lon - self.min_lon) / self.lon_step

        def _snap(ratio: float) -> float:
            whole = math.floor(ratio)
            nxt = whole + 1.0
            if 0.0 < nxt - ratio <= 1e-9:
                ratio = nxt
            whole = math.floor(ratio)
            if whole < ratio <= whole + 1e-9:
                ratio = whole
            return ratio

        fy, fx = _snap(fy), _snap(fx)
        r0 = min(int(math.floor(fy)), self.rows - 2)
        c0 = min(int(math.floor(fx)), self.cols - 2)
        ty, tx = fy - r0, fx - c0
        v00 = self.values[r0 * self.cols + c0]
        v01 = self.values[r0 * self.cols + c0 + 1]
        v10 = self.values[(r0 + 1) * self.cols + c0]
        v11 = self.values[(r0 + 1) * self.cols + c0 + 1]
        return (v00 + tx * (v01 - v00)) + ty * ((v10 + tx * (v11 - v10)) - (v00 + tx * (v01 - v00)))

    def magnetic_to_true(self, lat: float, lon: float, mag_deg: float) -> float:
        """Convert magnetic heading (deg) to true heading wrapped to [0, 360)."""
        return wrap_heading_deg(mag_deg + self.lookup(lat, lon))

    def true_to_magnetic(self, lat: float, lon: float, true_deg: float) -> float:
        """Convert true heading (deg) to magnetic heading wrapped to [0, 360)."""
        return wrap_heading_deg(true_deg - self.lookup(lat, lon))
