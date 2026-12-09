from dataclasses import dataclass
import math
from typing import Iterable, List, Tuple


@dataclass(frozen=True)
class Point3D:
    x: float
    y: float
    z: float


@dataclass(frozen=True)
class VoxelConfig:
    voxel_size: float


def validate_config(config: VoxelConfig) -> None:
    if not math.isfinite(config.voxel_size) or config.voxel_size <= 0.0:
        raise ValueError("voxel_size must be finite and strictly positive")


def is_valid_point(p: Point3D) -> bool:
    return math.isfinite(p.x) and math.isfinite(p.y) and math.isfinite(p.z)


def downsample_voxel_grid(
    points: Iterable[Point3D], config: VoxelConfig
) -> List[Point3D]:
    validate_config(config)
    inv = 1.0 / config.voxel_size
    grid: dict[Tuple[int, int, int], List[float]] = {}
    for p in points:
        if not is_valid_point(p):
            continue
        key = (math.floor(p.x * inv), math.floor(p.y * inv), math.floor(p.z * inv))
        acc = grid.get(key)
        if acc is None:
            grid[key] = [p.x, p.y, p.z, 1.0]
        else:
            acc[0] += p.x
            acc[1] += p.y
            acc[2] += p.z
            acc[3] += 1.0
    return [
        Point3D(acc[0] / acc[3], acc[1] / acc[3], acc[2] / acc[3])
        for key in sorted(grid.keys())
        for acc in (grid[key],)
    ]
