"""3D multi-hop relay chain placement along a link corridor."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Point3D:
    x: float
    y: float
    z: float


@dataclass(frozen=True)
class RelayConfig:
    max_hop_distance_m: float
    min_altitude_m: float
    max_relays: int


@dataclass(frozen=True)
class RelayPlan:
    relays: list[Point3D]
    hop_count: int
    hop_distance_m: float


def _is_finite_point(p: Point3D) -> bool:
    return math.isfinite(p.x) and math.isfinite(p.y) and math.isfinite(p.z)


def plan_relay_chain(src: Point3D, dst: Point3D, cfg: RelayConfig) -> RelayPlan:
    if not _is_finite_point(src) or not _is_finite_point(dst):
        raise ValueError("endpoints must be finite")
    if not math.isfinite(cfg.max_hop_distance_m) or cfg.max_hop_distance_m <= 0.0:
        raise ValueError("max_hop_distance_m must be > 0")
    if not math.isfinite(cfg.min_altitude_m) or cfg.min_altitude_m < 0.0:
        raise ValueError("min_altitude_m must be >= 0")

    total_dist = math.dist((src.x, src.y, src.z), (dst.x, dst.y, dst.z))
    if total_dist == 0.0 or total_dist <= cfg.max_hop_distance_m:
        return RelayPlan(relays=[], hop_count=1, hop_distance_m=total_dist)

    ratio = total_dist / cfg.max_hop_distance_m
    whole = math.floor(ratio)
    if whole < ratio <= whole + 1e-9:
        ratio = whole
    hop_count = math.ceil(ratio)
    needed = hop_count - 1
    if needed > cfg.max_relays:
        raise ValueError(f"needed {needed} relays, max_relays is {cfg.max_relays}")

    relays = [
        Point3D(
            x=src.x + (dst.x - src.x) * (i / hop_count),
            y=src.y + (dst.y - src.y) * (i / hop_count),
            z=max(src.z + (dst.z - src.z) * (i / hop_count), cfg.min_altitude_m),
        )
        for i in range(1, hop_count)
    ]
    return RelayPlan(relays=relays, hop_count=hop_count, hop_distance_m=total_dist / hop_count)
