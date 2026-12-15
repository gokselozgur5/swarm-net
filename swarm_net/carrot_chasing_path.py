"""2D lookahead carrot-chasing waypoint-segment path follower."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Point2D:
    x: float
    y: float


@dataclass(frozen=True)
class CarrotChasingConfig:
    lookahead_dist: float
    yaw_gain: float
    max_yaw_rate: float


@dataclass(frozen=True)
class CarrotChasingOutput:
    carrot_point: Point2D
    desired_heading_rad: float
    yaw_rate_cmd: float
    cross_track_error: float


def wrap_angle_pi(angle_rad: float) -> float:
    if not math.isfinite(angle_rad):
        raise ValueError("angle_rad must be finite")
    if -math.pi <= angle_rad < math.pi:
        return angle_rad
    return (angle_rad + math.pi) % (2.0 * math.pi) - math.pi


def compute_carrot_chasing(
    pos: Point2D,
    heading_rad: float,
    wp_start: Point2D,
    wp_end: Point2D,
    cfg: CarrotChasingConfig,
) -> CarrotChasingOutput:
    vals = (
        pos.x, pos.y, heading_rad, wp_start.x, wp_start.y, wp_end.x, wp_end.y,
        cfg.lookahead_dist, cfg.yaw_gain, cfg.max_yaw_rate,
    )
    if any(not math.isfinite(v) for v in vals):
        raise ValueError("Non-finite input")
    if cfg.lookahead_dist <= 0.0 or cfg.yaw_gain <= 0.0 or cfg.max_yaw_rate <= 0.0:
        raise ValueError("Invalid config: lookahead_dist, yaw_gain, max_yaw_rate must be > 0")
    dx, dy = wp_end.x - wp_start.x, wp_end.y - wp_start.y
    seg_len = math.hypot(dx, dy)
    if seg_len <= 1e-12:
        raise ValueError("Zero-length segment")
    ux, uy = dx / seg_len, dy / seg_len
    rx, ry = pos.x - wp_start.x, pos.y - wp_start.y
    proj = max(0.0, min(seg_len, rx * ux + ry * uy))
    carrot_s = min(seg_len, proj + cfg.lookahead_dist)
    carrot = Point2D(wp_start.x + carrot_s * ux, wp_start.y + carrot_s * uy)
    desired = math.atan2(carrot.y - pos.y, carrot.x - pos.x)
    err = wrap_angle_pi(desired - heading_rad)
    yaw_rate = max(-cfg.max_yaw_rate, min(cfg.max_yaw_rate, cfg.yaw_gain * err))
    return CarrotChasingOutput(carrot, desired, yaw_rate, rx * uy - ry * ux)
