"""2D aviation wind-triangle solver for WCA, required heading, and groundspeed."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class WindTriangleSolution:
    """Result of the 2D aviation wind-triangle solver."""

    wca_deg: float
    required_heading_deg: float
    groundspeed: float


def normalize_deg(deg: float) -> float:
    """Normalize an angle in degrees to [0, 360)."""
    if not math.isfinite(deg):
        raise ValueError("deg must be finite")
    wrapped = deg % 360.0
    if wrapped == 360.0:
        return 0.0
    return wrapped


def solve_wind_triangle(
    tas: float,
    desired_track_deg: float,
    wind_from_deg: float,
    wind_speed: float,
) -> WindTriangleSolution:
    """Solve for WCA, required true heading, and groundspeed."""
    if not all(math.isfinite(v) for v in (tas, desired_track_deg, wind_from_deg, wind_speed)):
        raise ValueError("All inputs must be finite numbers.")
    if tas <= 0.0:
        raise ValueError("TAS must be strictly positive.")
    if wind_speed < 0.0:
        raise ValueError("Wind speed must be non-negative.")

    wind_angle_rad = math.radians(wind_from_deg - desired_track_deg)
    sin_wca = (wind_speed / tas) * math.sin(wind_angle_rad)
    if abs(sin_wca) >= 1.0:
        raise ValueError("Crosswind component exceeds TAS.")

    wca_rad = math.asin(sin_wca)
    wca_deg = math.degrees(wca_rad)
    required_heading_deg = normalize_deg(desired_track_deg + wca_deg)
    groundspeed = tas * math.cos(wca_rad) - wind_speed * math.cos(wind_angle_rad)
    if groundspeed <= 0.0:
        raise ValueError("Headwind prevents positive groundspeed.")

    return WindTriangleSolution(
        wca_deg=wca_deg,
        required_heading_deg=required_heading_deg,
        groundspeed=groundspeed,
    )
