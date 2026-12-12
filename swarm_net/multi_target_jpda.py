"""Mahalanobis-gated multi-target track association and lifecycle manager."""

from dataclasses import dataclass, field
from enum import Enum
import math


class TrackState(Enum):
    TENTATIVE = "tentative"
    CONFIRMED = "confirmed"
    COASTED = "coasted"


@dataclass
class JpdaConfig:
    gate_threshold: float = 9.21
    confirm_hits: int = 3
    max_coast_misses: int = 5
    process_noise: float = 0.5


@dataclass
class Track:
    id: int
    pos: list[float]
    vel: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
    cov_diag: list[float] = field(default_factory=lambda: [1.0, 1.0, 1.0])
    state: TrackState = TrackState.TENTATIVE
    hits: int = 1
    misses: int = 0


def _validate_vec3(v: list[float] | tuple[float, float, float]) -> None:
    if len(v) != 3 or not all(math.isfinite(x) for x in v):
        raise ValueError("Vector must contain 3 finite floats")


class JpdaTracker:
    def __init__(self, config: JpdaConfig | None = None) -> None:
        self.config = config or JpdaConfig()
        self.tracks: list[Track] = []
        self._next_id = 1

    @staticmethod
    def mahalanobis_sq(track: Track, meas: list[float] | tuple[float, float, float]) -> float:
        for cov in track.cov_diag:
            if cov < 1e-6:
                raise ValueError("cov_diag must be at least 1e-6")
        return sum((meas[i] - track.pos[i]) ** 2 / max(track.cov_diag[i], 1e-6) for i in range(3))

    def step(self, detections: list[list[float] | tuple[float, float, float]], dt: float) -> None:
        if not math.isfinite(dt) or dt < 0.0:
            raise ValueError("dt must be finite and non-negative")
        for d in detections:
            _validate_vec3(d)
        if not math.isfinite(self.config.process_noise):
            raise ValueError("process_noise must be finite")
        for t in self.tracks:
            for i in range(3):
                t.pos[i] += t.vel[i] * dt
                t.cov_diag[i] += self.config.process_noise * dt
        if not math.isfinite(self.config.gate_threshold):
            raise ValueError("gate_threshold must be finite")
        if not math.isfinite(self.config.confirm_hits):
            raise ValueError("confirm_hits must be finite")
        used = [False] * len(detections)
        for t in self.tracks:
            best = min(
                ((idx, self.mahalanobis_sq(t, d)) for idx, d in enumerate(detections) if not used[idx]),
                key=lambda x: x[1],
                default=None,
            )
            if best is not None and best[1] <= self.config.gate_threshold:
                idx = best[0]
                used[idx] = True
                d = detections[idx]
                for i in range(3):
                    if dt > 0.0:
                        t.vel[i] = 0.5 * t.vel[i] + 0.5 * (d[i] - t.pos[i]) / dt
                    t.pos[i] = float(d[i])
                    t.cov_diag[i] = 1.0
                t.hits += 1
                t.misses = 0
                if t.hits >= self.config.confirm_hits:
                    t.state = TrackState.CONFIRMED
            else:
                t.misses += 1
                if t.state == TrackState.CONFIRMED:
                    t.state = TrackState.COASTED
        if not math.isfinite(self.config.max_coast_misses):
            raise ValueError("max_coast_misses must be finite")
        self.tracks = [t for t in self.tracks if t.misses <= self.config.max_coast_misses]
        for idx, d in enumerate(detections):
            if not used[idx]:
                self.tracks.append(Track(id=self._next_id, pos=[float(x) for x in d]))
                self._next_id += 1
