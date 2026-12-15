"""2D Dubins curvature-constrained shortest-path planner."""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum


class DubinsWord(str, Enum):
    """Canonical Dubins path word types."""

    LSL = "LSL"
    RSR = "RSR"
    LSR = "LSR"
    RSL = "RSL"
    RLR = "RLR"
    LRL = "LRL"


@dataclass(frozen=True)
class DubinsPath:
    """Normalized and metric Dubins path solution."""

    word: DubinsWord
    lengths: tuple[float, float, float]
    turn_radius: float

    @property
    def total_length(self) -> float:
        """Total metric path length."""
        return (self.lengths[0] + self.lengths[1] + self.lengths[2]) * self.turn_radius


def _mod2pi(angle: float) -> float:
    """Wrap angle into [0, 2*pi)."""
    if not math.isfinite(angle):
        raise ValueError("angle must be finite")
    wrapped = angle % (2.0 * math.pi)
    if wrapped >= 2.0 * math.pi:
        return 0.0
    return wrapped


def _lsl(alpha: float, beta: float, d: float) -> tuple[float, float, float] | None:
    sa, sb, ca, cb = math.sin(alpha), math.sin(beta), math.cos(alpha), math.cos(beta)
    p_sq = 2.0 + d * d - 2.0 * math.cos(alpha - beta) + 2.0 * d * (sa - sb)
    if p_sq < 0.0:
        return None
    tmp = math.atan2(cb - ca, d + sa - sb)
    return _mod2pi(tmp - alpha), math.sqrt(p_sq), _mod2pi(beta - tmp)


def _rsr(alpha: float, beta: float, d: float) -> tuple[float, float, float] | None:
    sa, sb, ca, cb = math.sin(alpha), math.sin(beta), math.cos(alpha), math.cos(beta)
    p_sq = 2.0 + d * d - 2.0 * math.cos(alpha - beta) + 2.0 * d * (sb - sa)
    if p_sq < 0.0:
        return None
    tmp = math.atan2(ca - cb, d - sa + sb)
    return _mod2pi(alpha - tmp), math.sqrt(p_sq), _mod2pi(tmp - beta)


def _lsr(alpha: float, beta: float, d: float) -> tuple[float, float, float] | None:
    sa, sb, ca, cb = math.sin(alpha), math.sin(beta), math.cos(alpha), math.cos(beta)
    p_sq = -2.0 + d * d + 2.0 * math.cos(alpha - beta) + 2.0 * d * (sa + sb)
    if p_sq < 0.0:
        return None
    p = math.sqrt(p_sq)
    tmp = math.atan2(-ca - cb, d + sa + sb) - math.atan2(-2.0, p)
    return _mod2pi(tmp - alpha), p, _mod2pi(tmp - beta)


def _rsl(alpha: float, beta: float, d: float) -> tuple[float, float, float] | None:
    sa, sb, ca, cb = math.sin(alpha), math.sin(beta), math.cos(alpha), math.cos(beta)
    p_sq = -2.0 + d * d + 2.0 * math.cos(alpha - beta) - 2.0 * d * (sa + sb)
    if p_sq < 0.0:
        return None
    p = math.sqrt(p_sq)
    tmp = math.atan2(ca + cb, d - sa - sb) - math.atan2(2.0, p)
    return _mod2pi(alpha - tmp), p, _mod2pi(beta - tmp)


def _rlr(alpha: float, beta: float, d: float) -> tuple[float, float, float] | None:
    sa, sb, ca, cb = math.sin(alpha), math.sin(beta), math.cos(alpha), math.cos(beta)
    tmp = (6.0 - d * d + 2.0 * math.cos(alpha - beta) + 2.0 * d * (sa - sb)) / 8.0
    if abs(tmp) > 1.0:
        return None
    p = _mod2pi(2.0 * math.pi - math.acos(tmp))
    t = _mod2pi(alpha - math.atan2(ca - cb, d - sa + sb) + p / 2.0)
    return t, p, _mod2pi(alpha - beta - t + p)


def _lrl(alpha: float, beta: float, d: float) -> tuple[float, float, float] | None:
    sa, sb, ca, cb = math.sin(alpha), math.sin(beta), math.cos(alpha), math.cos(beta)
    tmp = (6.0 - d * d + 2.0 * math.cos(alpha - beta) + 2.0 * d * (sb - sa)) / 8.0
    if abs(tmp) > 1.0:
        return None
    p = _mod2pi(2.0 * math.pi - math.acos(tmp))
    t = _mod2pi(-alpha - math.atan2(ca - cb, d + sa - sb) + p / 2.0)
    return t, p, _mod2pi(beta - alpha - t + p)


_WORD_SOLVERS = (
    (DubinsWord.LSL, _lsl),
    (DubinsWord.RSR, _rsr),
    (DubinsWord.LSR, _lsr),
    (DubinsWord.RSL, _rsl),
    (DubinsWord.RLR, _rlr),
    (DubinsWord.LRL, _lrl),
)


def _validate_pose(pose: tuple[float, float, float], name: str) -> None:
    if not all(math.isfinite(v) for v in pose):
        raise ValueError(f"{name} pose must be finite")


def plan_dubins_path(
    start: tuple[float, float, float],
    goal: tuple[float, float, float],
    turn_radius: float,
) -> DubinsPath:
    """Compute the shortest 2D Dubins path between two SE(2) poses."""
    if not math.isfinite(turn_radius) or turn_radius <= 0.0:
        raise ValueError("turn_radius must be positive and finite")
    _validate_pose(start, "start")
    _validate_pose(goal, "goal")
    dx = goal[0] - start[0]
    dy = goal[1] - start[1]
    d = math.hypot(dx, dy) / turn_radius
    theta = _mod2pi(math.atan2(dy, dx))
    alpha = _mod2pi(start[2] - theta)
    beta = _mod2pi(goal[2] - theta)
    if d == 0.0 and 0.0 < abs(_mod2pi(beta - alpha)) <= 1e-12:
        raise ValueError("heading gap must exceed 1e-12")
    if d == 0.0 and math.isclose(_mod2pi(beta - alpha), 0.0, abs_tol=1e-12):
        return DubinsPath(word=DubinsWord.LSL, lengths=(0.0, 0.0, 0.0), turn_radius=turn_radius)
    best: DubinsPath | None = None
    for word, solver in _WORD_SOLVERS:
        lengths = solver(alpha, beta, d)
        if lengths is None:
            continue
        candidate = DubinsPath(word=word, lengths=lengths, turn_radius=turn_radius)
        if best is None or candidate.total_length < best.total_length:
            best = candidate
    if best is None:
        raise RuntimeError("No valid Dubins path found")
    return best


def _step_segment(
    x: float, y: float, yaw: float, seg_type: str, arc_len: float, radius: float
) -> tuple[float, float, float]:
    if seg_type == "S":
        return x + arc_len * radius * math.cos(yaw), y + arc_len * radius * math.sin(yaw), yaw
    turn = arc_len if seg_type == "L" else -arc_len
    new_yaw = yaw + turn
    dx = radius * (math.sin(new_yaw) - math.sin(yaw)) if seg_type == "L" else radius * (math.sin(yaw) - math.sin(new_yaw))
    dy = radius * (math.cos(yaw) - math.cos(new_yaw)) if seg_type == "L" else radius * (math.cos(new_yaw) - math.cos(yaw))
    return x + dx, y + dy, _mod2pi(new_yaw)


def sample_dubins_path(
    start: tuple[float, float, float], path: DubinsPath, step_size: float
) -> list[tuple[float, float, float]]:
    """Sample SE(2) poses along a DubinsPath at fixed metric step_size."""
    if not math.isfinite(step_size) or step_size <= 0.0:
        raise ValueError("step_size must be positive and finite")
    _validate_pose(start, "start")
    total = path.total_length
    if total == 0.0:
        return [(start[0], start[1], _mod2pi(start[2]))]
    poses: list[tuple[float, float, float]] = []
    ratio = total / step_size
    whole = math.floor(ratio)
    if whole < ratio <= whole + 1e-9:
        ratio = whole
    n_steps = max(1, int(math.ceil(ratio)))
    for i in range(n_steps + 1):
        s_norm = (total * i / n_steps) / path.turn_radius
        x, y, yaw = start[0], start[1], start[2]
        rem = s_norm
        for seg_type, seg_len in zip(path.word.value, path.lengths):
            if rem <= 0.0:
                break
            step = min(rem, seg_len)
            x, y, yaw = _step_segment(x, y, yaw, seg_type, step, path.turn_radius)
            rem -= step
        poses.append((x, y, _mod2pi(yaw)))
    return poses
