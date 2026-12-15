from dataclasses import dataclass
import math
from typing import Sequence


@dataclass(frozen=True)
class GeoidUndulationGrid:
    lat_min_deg: float
    lon_min_deg: float
    step_deg: float
    rows: int
    cols: int
    values_m: tuple[float, ...]

    def __post_init__(self) -> None:
        if self.rows < 2 or self.cols < 2 or len(self.values_m) != self.rows * self.cols:
            raise ValueError("invalid grid dimensions")
        if not math.isfinite(self.step_deg) or self.step_deg <= 0.0:
            raise ValueError("invalid grid step")
        if not (math.isfinite(self.lat_min_deg) and math.isfinite(self.lon_min_deg)):
            raise ValueError("non-finite grid origin")
        if any(not math.isfinite(v) for v in self.values_m):
            raise ValueError("non-finite grid value")
        lat_max = self.lat_min_deg + self.step_deg * (self.rows - 1)
        lon_max = self.lon_min_deg + self.step_deg * (self.cols - 1)
        if self.lat_min_deg < -90.0 or lat_max > 90.0 or self.lon_min_deg < -180.0 or lon_max > 180.0:
            raise ValueError("grid out of geographic bounds")

    @classmethod
    def from_sequence(
        cls, lat_min_deg: float, lon_min_deg: float, step_deg: float, rows: int, cols: int, values_m: Sequence[float]
    ) -> "GeoidUndulationGrid":
        return cls(lat_min_deg, lon_min_deg, step_deg, rows, cols, tuple(float(v) for v in values_m))

    def undulation_m(self, lat_deg: float, lon_deg: float) -> float:
        if not (math.isfinite(lat_deg) and math.isfinite(lon_deg)):
            raise ValueError("non-finite coordinates")
        lat_max = self.lat_min_deg + self.step_deg * (self.rows - 1)
        lon_max = self.lon_min_deg + self.step_deg * (self.cols - 1)
        if lat_deg < self.lat_min_deg or lat_deg > lat_max or lon_deg < self.lon_min_deg or lon_deg > lon_max:
            raise ValueError("coordinates out of grid bounds")
        fy = (lat_deg - self.lat_min_deg) / self.step_deg
        fx = (lon_deg - self.lon_min_deg) / self.step_deg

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
        v0 = self.values_m[r0 * self.cols + c0] * (1.0 - tx) + self.values_m[r0 * self.cols + c0 + 1] * tx
        v1 = self.values_m[(r0 + 1) * self.cols + c0] * (1.0 - tx) + self.values_m[(r0 + 1) * self.cols + c0 + 1] * tx
        return v0 * (1.0 - ty) + v1 * ty

    def hae_to_msl_m(self, lat_deg: float, lon_deg: float, hae_m: float) -> float:
        if not math.isfinite(hae_m):
            raise ValueError("non-finite altitude")
        return hae_m - self.undulation_m(lat_deg, lon_deg)

    def msl_to_hae_m(self, lat_deg: float, lon_deg: float, msl_m: float) -> float:
        if not math.isfinite(msl_m):
            raise ValueError("non-finite altitude")
        return msl_m + self.undulation_m(lat_deg, lon_deg)
