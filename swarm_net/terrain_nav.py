"""Terrain-referenced navigation (TRN) height-matching filter."""

from __future__ import annotations

import math
import random
from dataclasses import dataclass


@dataclass(frozen=True)
class TerrainMap:
    """2D elevation grid with bilinear interpolation."""

    grid: list[list[float]]
    resolution: float = 1.0
    origin_x: float = 0.0
    origin_y: float = 0.0

    def height_at(self, x: float, y: float) -> float:
        """Return interpolated terrain elevation at (x, y)."""
        rows = len(self.grid)
        cols = len(self.grid[0]) if rows else 0
        if rows == 0 or cols == 0:
            raise ValueError("Terrain grid must be non-empty")
        if not math.isfinite(self.resolution) or self.resolution <= 0.0:
            raise ValueError("Terrain resolution must be finite and positive")
        if not (math.isfinite(x) and math.isfinite(y)):
            raise ValueError("Query coordinates must be finite")
        gx = min(max((x - self.origin_x) / self.resolution, 0.0), cols - 1.0)
        gy = min(max((y - self.origin_y) / self.resolution, 0.0), rows - 1.0)

        def _snap(ratio: float) -> float:
            whole = math.floor(ratio)
            nxt = whole + 1.0
            if 0.0 < nxt - ratio <= 1e-9:
                ratio = nxt
            whole = math.floor(ratio)
            if whole < ratio <= whole + 1e-9:
                ratio = whole
            return ratio

        gx, gy = _snap(gx), _snap(gy)
        x0, y0 = int(math.floor(gx)), int(math.floor(gy))
        x1, y1 = min(x0 + 1, cols - 1), min(y0 + 1, rows - 1)
        fx, fy = gx - x0, gy - y0
        h00 = self.grid[y0][x0]
        h10 = self.grid[y0][x1]
        h01 = self.grid[y1][x0]
        h11 = self.grid[y1][x1]
        return (
            h00 * (1.0 - fx) * (1.0 - fy)
            + h10 * fx * (1.0 - fy)
            + h01 * (1.0 - fx) * fy
            + h11 * fx * fy
        )


class TerrainNavFilter:
    """Particle-based terrain height-matching navigation filter."""

    def __init__(
        self,
        terrain: TerrainMap,
        init_x: float,
        init_y: float,
        init_std: float = 5.0,
        num_particles: int = 200,
        seed: int = 42,
    ) -> None:
        self.terrain = terrain
        self._rng = random.Random(seed)
        w = 1.0 / num_particles
        self.particles = []
        if num_particles == 1:
            self.particles.append(
                [
                    init_x + self._rng.gauss(0.0, init_std),
                    init_y + self._rng.gauss(0.0, init_std),
                    1.0,
                ]
            )
        else:
            for _ in range(num_particles - 1):
                self.particles.append(
                    [
                        init_x + self._rng.gauss(0.0, init_std),
                        init_y + self._rng.gauss(0.0, init_std),
                        w,
                    ]
                )
            last_weight = 1.0 - sum(p[2] for p in self.particles)
            self.particles.append(
                [
                    init_x + self._rng.gauss(0.0, init_std),
                    init_y + self._rng.gauss(0.0, init_std),
                    last_weight,
                ]
            )

    def predict(self, dx: float, dy: float, process_std: float = 0.5) -> None:
        """Propagate particles with displacement and process noise."""
        if not (
            math.isfinite(dx)
            and math.isfinite(dy)
            and math.isfinite(process_std)
            and process_std >= 0.0
        ):
            return
        for p in self.particles:
            p[0] += dx + self._rng.gauss(0.0, process_std)
            p[1] += dy + self._rng.gauss(0.0, process_std)

    def update(self, baro_alt: float, radar_agl: float, meas_std: float = 1.0) -> None:
        """Update particle weights from barometric minus radar AGL height."""
        if not (
            math.isfinite(baro_alt)
            and math.isfinite(radar_agl)
            and math.isfinite(meas_std)
            and meas_std > 0.0
        ):
            return
        z_obs = baro_alt - radar_agl
        inv_2var = 1.0 / (2.0 * meas_std * meas_std)
        total = 0.0
        for p in self.particles:
            err = z_obs - self.terrain.height_at(p[0], p[1])
            p[2] *= math.exp(-err * err * inv_2var)
            total += p[2]
        if 0.0 < total <= 1e-12:
            raise ValueError("particle weight must exceed 1e-12")
        if not math.isfinite(total) or total <= 1e-12:
            n = len(self.particles)
            if n == 1:
                self.particles[0][2] = 1.0
            else:
                w = 1.0 / n
                for p in self.particles[:-1]:
                    p[2] = w
                self.particles[-1][2] = 1.0 - sum(p[2] for p in self.particles[:-1])
            return
        for p in self.particles:
            p[2] /= total
        ess = 1.0 / sum(p[2] * p[2] for p in self.particles)
        if ess < 0.5 * len(self.particles):
            self._resample()

    def _resample(self) -> None:
        n = len(self.particles)
        step = 1.0 / n
        r = self._rng.uniform(0.0, step)
        cdf, i, out = self.particles[0][2], 0, []
        for m in range(n):
            u = r + m * step
            while u > cdf and i < n - 1:
                i += 1
                cdf += self.particles[i][2]
            out.append([self.particles[i][0], self.particles[i][1], step])
        self.particles = out

    def estimate(self) -> tuple[float, float, float]:
        """Return weighted mean (x, y) and RMS position spread."""
        mx = sum(p[0] * p[2] for p in self.particles)
        xs = [p[0] for p in self.particles]
        ws = [p[2] for p in self.particles]
        if min(xs) == max(xs) and min(ws) == max(ws):
            mx = min(xs)
        my = sum(p[1] * p[2] for p in self.particles)
        ys = [p[1] for p in self.particles]
        if min(ys) == max(ys) and min(ws) == max(ws):
            my = min(ys)
        var = sum(((p[0] - mx) ** 2 + (p[1] - my) ** 2) * p[2] for p in self.particles)
        return mx, my, math.sqrt(var)
