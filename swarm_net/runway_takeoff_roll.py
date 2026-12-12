"""Fixed-wing UAV takeoff ground-roll and runway sufficiency calculator."""

from dataclasses import dataclass
import math

GRAVITY_MPS2 = 9.80665
LIFTOFF_STALL_FACTOR = 1.15


@dataclass(frozen=True)
class TakeoffConfig:
    mass_kg: float
    thrust_n: float
    wing_area_m2: float
    cl_max: float
    air_density_kg_m3: float
    rolling_friction: float
    headwind_mps: float
    slope_rad: float
    runway_length_m: float


@dataclass(frozen=True)
class TakeoffResult:
    liftoff_airspeed_mps: float
    ground_speed_mps: float
    net_accel_mps2: float
    ground_roll_m: float
    margin_m: float
    is_safe: bool


def compute_takeoff_roll(cfg: TakeoffConfig) -> TakeoffResult:
    for name in ("mass_kg", "thrust_n", "wing_area_m2", "cl_max", "air_density_kg_m3", "runway_length_m"):
        val = getattr(cfg, name)
        if not math.isfinite(val) or val <= 0.0:
            raise ValueError(f"invalid positive input: {name}")
    if not math.isfinite(cfg.rolling_friction) or cfg.rolling_friction < 0.0:
        raise ValueError("invalid rolling_friction")
    if not math.isfinite(cfg.headwind_mps) or not math.isfinite(cfg.slope_rad):
        raise ValueError("invalid wind or slope")
    weight_n = cfg.mass_kg * GRAVITY_MPS2
    v_stall = math.sqrt(2.0 * weight_n / (cfg.air_density_kg_m3 * cfg.wing_area_m2 * cfg.cl_max))
    v_liftoff = LIFTOFF_STALL_FACTOR * v_stall
    if cfg.headwind_mps > v_liftoff:
        raise ValueError("headwind_mps must not exceed liftoff airspeed")
    v_ground = max(v_liftoff - cfg.headwind_mps, 0.0)
    drag_slope_n = weight_n * (cfg.rolling_friction * math.cos(cfg.slope_rad) + math.sin(cfg.slope_rad))
    net_accel = (cfg.thrust_n - drag_slope_n) / cfg.mass_kg
    if net_accel <= 0.0:
        raise ValueError("insufficient thrust for takeoff")
    ground_roll_m = (v_ground * v_ground) / (2.0 * net_accel)
    margin_m = cfg.runway_length_m - ground_roll_m
    return TakeoffResult(v_liftoff, v_ground, net_accel, ground_roll_m, margin_m, margin_m >= 0.0)
