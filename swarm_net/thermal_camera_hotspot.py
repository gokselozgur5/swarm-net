"""2D IR thermal frame hotspot threshold detector and intensity-weighted centroid estimator."""

from dataclasses import dataclass
import math
from typing import Optional, Sequence


@dataclass(frozen=True)
class ThermalHotspot:
    centroid_x: float
    centroid_y: float
    max_temp_c: float
    pixel_count: int


def detect_hotspot(
    frame: Sequence[float],
    width: int,
    height: int,
    threshold_c: float = 50.0,
) -> Optional[ThermalHotspot]:
    """Detect hotspot pixels above threshold_c and return intensity-weighted centroid."""
    if not math.isfinite(threshold_c):
        raise ValueError("threshold_c must be finite")
    if width <= 0 or height <= 0 or len(frame) == 0:
        raise ValueError("frame, width, and height must be non-empty")
    if len(frame) != width * height:
        raise ValueError("frame length does not match width * height")

    sum_w = 0.0
    sum_x = 0.0
    sum_y = 0.0
    max_temp = float("-inf")
    count = 0

    for idx, temp in enumerate(frame):
        if not math.isfinite(temp):
            raise ValueError("frame contains non-finite value")
        if temp >= threshold_c:
            if temp - threshold_c < 1e-9:
                raise ValueError("hotspot excess must be at least 1e-9")
            weight = max(temp - threshold_c, 1e-9)
            sum_w += weight
            sum_x += (idx % width) * weight
            sum_y += (idx // width) * weight
            if temp > max_temp:
                max_temp = temp
            count += 1

    if count == 0:
        return None

    return ThermalHotspot(
        centroid_x=sum_x / sum_w,
        centroid_y=sum_y / sum_w,
        max_temp_c=max_temp,
        pixel_count=count,
    )
