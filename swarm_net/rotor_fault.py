"""Hex and quadrotor loss control allocation and degraded hover decision."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math


class AirframeKind(str, Enum):
    """Supported multirotor airframe geometries."""

    QUAD_X = "quad_x"
    QUAD_PLUS = "quad_plus"
    HEX_X = "hex_x"
    HEX_PLUS = "hex_plus"


class FlightControlMode(str, Enum):
    """Flight control operating mode under rotor health status."""

    NOMINAL_HOVER = "nominal_hover"
    DEGRADED_HOVER = "degraded_hover"
    CONTROLLED_SPIN_DESCENT = "controlled_spin_descent"
    EMERGENCY_CUTOFF = "emergency_cutoff"


@dataclass(frozen=True)
class RotorSpec:
    """Physical placement and thrust bounds of a single rotor."""

    rotor_id: int
    x_m: float
    y_m: float
    spin_dir: int
    max_thrust_n: float
    min_thrust_n: float = 0.0


@dataclass(frozen=True)
class WrenchCommand:
    """Desired total thrust and body-axis moments."""

    thrust_n: float
    roll_nm: float = 0.0
    pitch_nm: float = 0.0
    yaw_nm: float = 0.0


@dataclass(frozen=True)
class RotorFaultConfig:
    """Validated parameters for rotor loss control allocation."""

    yaw_torque_per_newton: float = 0.05
    nominal_health_threshold: float = 0.95
    active_health_threshold: float = 0.05
    thrust_tolerance_n: float = 0.25
    moment_tolerance_nm: float = 0.08
    yaw_tolerance_nm: float = 0.05
    damping: float = 1e-9
    spin_descent_thrust_ratio: float = 0.85
    latch_confirm_steps: int = 2


def validate_rotor_fault_config(cfg: RotorFaultConfig) -> None:
    """Validate aerodynamic torque coefficient, tolerances, and latch steps."""
    vals = (
        cfg.yaw_torque_per_newton, cfg.nominal_health_threshold,
        cfg.active_health_threshold, cfg.thrust_tolerance_n,
        cfg.moment_tolerance_nm, cfg.yaw_tolerance_nm,
        cfg.damping, cfg.spin_descent_thrust_ratio,
    )
    if not all(math.isfinite(v) for v in vals):
        raise ValueError("all numeric configuration values must be finite")
    if cfg.yaw_torque_per_newton <= 0.0 or cfg.damping <= 0.0:
        raise ValueError("yaw_torque_per_newton and damping must be > 0")
    if not (0.0 < cfg.active_health_threshold < cfg.nominal_health_threshold <= 1.0):
        raise ValueError("health thresholds must satisfy 0 < active < nominal <= 1")
    if cfg.thrust_tolerance_n <= 0.0 or cfg.moment_tolerance_nm <= 0.0 or cfg.yaw_tolerance_nm <= 0.0:
        raise ValueError("wrench tolerances must be > 0")
    if not (0.2 <= cfg.spin_descent_thrust_ratio < 1.0) or cfg.latch_confirm_steps < 1:
        raise ValueError("spin_descent_thrust_ratio in [0.2, 1.0) and latch_confirm_steps >= 1 required")


def validate_wrench_command(cmd: WrenchCommand) -> None:
    """Validate that desired thrust and body moments are finite and thrust >= 0."""
    vals = (cmd.thrust_n, cmd.roll_nm, cmd.pitch_nm, cmd.yaw_nm)
    if not all(math.isfinite(v) for v in vals) or cmd.thrust_n < 0.0:
        raise ValueError("wrench values must be finite with thrust_n >= 0")


_AIRFRAME_LAYOUT: dict[AirframeKind, tuple[int, float]] = {
    AirframeKind.QUAD_X: (4, 45.0),
    AirframeKind.QUAD_PLUS: (4, 0.0),
    AirframeKind.HEX_X: (6, 30.0),
    AirframeKind.HEX_PLUS: (6, 0.0),
}


def build_airframe_rotors(
    kind: AirframeKind,
    arm_length_m: float = 0.25,
    max_thrust_n: float = 12.0,
    min_thrust_n: float = 0.0,
) -> tuple[RotorSpec, ...]:
    """Construct symmetric quad or hex rotor specs around the body center."""
    if not (math.isfinite(arm_length_m) and arm_length_m > 0.0):
        raise ValueError("arm_length_m must be finite and > 0")
    if not (math.isfinite(max_thrust_n) and math.isfinite(min_thrust_n)) or min_thrust_n < 0.0 or max_thrust_n <= min_thrust_n:
        raise ValueError("require 0 <= min_thrust_n < max_thrust_n")
    count, offset_deg = _AIRFRAME_LAYOUT[kind]
    step_deg = 360.0 / count
    rotors: list[RotorSpec] = []
    for idx in range(count):
        angle = math.radians(offset_deg + idx * step_deg)
        spin = 1 if idx % 2 == 0 else -1
        rotors.append(RotorSpec(idx, arm_length_m * math.cos(angle), arm_length_m * math.sin(angle), spin, max_thrust_n, min_thrust_n))
    return tuple(rotors)


def validate_rotor_specs(rotors: tuple[RotorSpec, ...]) -> None:
    """Validate rotor count, bounds, coordinates, and spin directions."""
    if len(rotors) < 3:
        raise ValueError("at least 3 rotors are required")
    for rotor in rotors:
        if not (math.isfinite(rotor.x_m) and math.isfinite(rotor.y_m) and math.isfinite(rotor.max_thrust_n) and math.isfinite(rotor.min_thrust_n)):
            raise ValueError("rotor geometry and thrust limits must be finite")
        if rotor.spin_dir not in (-1, 1) or rotor.min_thrust_n < 0.0 or rotor.max_thrust_n <= rotor.min_thrust_n:
            raise ValueError("rotor requires spin_dir in (-1, 1) and 0 <= min_thrust_n < max_thrust_n")


def normalize_health_mask(rotors: tuple[RotorSpec, ...], health_mask: tuple[float, ...] | list[float] | None) -> tuple[float, ...]:
    """Validate and normalize per-rotor health factors in [0.0, 1.0]."""
    if health_mask is None:
        return tuple(1.0 for _ in rotors)
    if len(health_mask) != len(rotors):
        raise ValueError(f"health_mask length {len(health_mask)} != rotor count {len(rotors)}")
    out = tuple(float(h) for h in health_mask)
    if not all(math.isfinite(h) and 0.0 <= h <= 1.0 for h in out):
        raise ValueError("all health_mask values must be finite and within [0.0, 1.0]")
    return out


def build_effectiveness_matrix(
    rotors: tuple[RotorSpec, ...],
    cfg: RotorFaultConfig,
    include_yaw: bool = True,
) -> list[list[float]]:
    """Build 4xN (or 3xN without yaw) control effectiveness matrix B."""
    rows = [
        [1.0 for _ in rotors],
        [-r.y_m for r in rotors],
        [r.x_m for r in rotors],
    ]
    if include_yaw:
        rows.append([r.spin_dir * cfg.yaw_torque_per_newton for r in rotors])
    return rows


def compute_achieved_wrench(
    rotors: tuple[RotorSpec, ...],
    thrusts: tuple[float, ...] | list[float],
    cfg: RotorFaultConfig,
) -> WrenchCommand:
    """Compute realized thrust and body moments for a per-rotor thrust vector."""
    mat = build_effectiveness_matrix(rotors, cfg, include_yaw=True)
    vals = [sum(row[i] * thrusts[i] for i in range(len(rotors))) for row in mat]
    return WrenchCommand(vals[0], vals[1], vals[2], vals[3])


def _solve_linear_system(a: list[list[float]], b: list[float]) -> list[float]:
    """Solve square dense linear system A x = b with partial pivoting."""
    n = len(b)
    aug = [a[r][:] + [b[r]] for r in range(n)]
    for col in range(n):
        piv = max(range(col, n), key=lambda r: abs(aug[r][col]))
        aug[col], aug[piv] = aug[piv], aug[col]
        diag = aug[col][col]
        if abs(diag) < 1e-12:
            raise ValueError("singular control allocation matrix")
        for r in range(col + 1, n):
            factor = aug[r][col] / diag
            for c in range(col, n + 1):
                aug[r][c] -= factor * aug[col][c]
    x = [0.0] * n
    for r in range(n - 1, -1, -1):
        rhs = aug[r][n] - sum(aug[r][c] * x[c] for c in range(r + 1, n))
        x[r] = rhs / aug[r][r]
    return x


@dataclass(frozen=True)
class AllocationResult:
    """Per-rotor thrust allocation and realized wrench residual."""

    rotor_thrusts_n: tuple[float, ...]
    achieved_wrench: WrenchCommand
    thrust_error_n: float
    roll_error_nm: float
    pitch_error_nm: float
    yaw_error_nm: float
    saturated_rotors: tuple[int, ...]
    active_rotors: tuple[int, ...]


def _compute_rotor_bounds(
    rotors: tuple[RotorSpec, ...],
    health: tuple[float, ...],
    cfg: RotorFaultConfig,
) -> tuple[list[float], list[float], list[float]]:
    lo: list[float] = []
    hi: list[float] = []
    weights: list[float] = []
    for rotor, h in zip(rotors, health):
        if h >= cfg.active_health_threshold:
            cap = rotor.max_thrust_n * h
            lo.append(min(rotor.min_thrust_n, cap))
            hi.append(cap)
            weights.append(h)
        else:
            lo.append(0.0)
            hi.append(0.0)
            weights.append(0.0)
    return lo, hi, weights


def solve_bounded_allocation(
    rotors: tuple[RotorSpec, ...],
    health_mask: tuple[float, ...] | list[float] | None,
    target: WrenchCommand,
    cfg: RotorFaultConfig = RotorFaultConfig(),
    include_yaw: bool = True,
) -> AllocationResult:
    """Allocate desired wrench across healthy rotors within thrust limits."""
    validate_rotor_fault_config(cfg)
    validate_rotor_specs(rotors)
    validate_wrench_command(target)
    health = normalize_health_mask(rotors, health_mask)
    lo, hi, w = _compute_rotor_bounds(rotors, health, cfg)
    b_mat = build_effectiveness_matrix(rotors, cfg, include_yaw=include_yaw)
    m, n = len(b_mat), len(rotors)
    tgt_vec = [target.thrust_n, target.roll_nm, target.pitch_nm, target.yaw_nm][:m]
    u = [0.0] * n
    for span in (hi[i] - lo[i] for i in range(n)):
        if 0.0 < span <= 1e-12:
            raise ValueError("thrust span must exceed 1e-12")
    free = {i for i in range(n) if hi[i] > lo[i] + 1e-12}
    for _ in range(n + 1):
        if not free:
            break
        rem = [tgt_vec[r] - sum(b_mat[r][j] * u[j] for j in range(n) if j not in free) for r in range(m)]
        gram = [[sum(b_mat[r][i] * w[i] * b_mat[c][i] for i in free) + (cfg.damping if r == c else 0.0) for c in range(m)] for r in range(m)]
        lam = _solve_linear_system(gram, rem)
        cand = {i: w[i] * sum(b_mat[r][i] * lam[r] for r in range(m)) for i in free}
        worst = max(free, key=lambda i: max(lo[i] - cand[i], cand[i] - hi[i]))
        residual = max(lo[worst] - cand[worst], cand[worst] - hi[worst])
        if 0.0 < residual <= 1e-9:
            raise ValueError("bound residual must exceed 1e-9")
        if residual <= 1e-9:
            for i in free:
                u[i] = cand[i]
            break
        u[worst] = min(hi[worst], max(lo[worst], cand[worst]))
        free.remove(worst)
    else:
        for i in free:
            u[i] = min(hi[i], max(lo[i], u[i]))
    achieved = compute_achieved_wrench(rotors, u, cfg)
    active = tuple(rotors[i].rotor_id for i in range(n) if hi[i] > 0.0)
    sat = tuple(rotors[i].rotor_id for i in range(n) if hi[i] > 0.0 and (u[i] >= hi[i] - 1e-6 or u[i] <= lo[i] + 1e-6))
    return AllocationResult(tuple(u), achieved, target.thrust_n - achieved.thrust_n, target.roll_nm - achieved.roll_nm, target.pitch_nm - achieved.pitch_nm, target.yaw_nm - achieved.yaw_nm, sat, active)


@dataclass(frozen=True)
class ControlDecision:
    """Flight mode decision, allocation output, and authority diagnostics."""

    mode: FlightControlMode
    allocation: AllocationResult
    available_thrust_n: float
    thrust_margin_n: float
    yaw_authority_lost: bool
    healthy_rotor_count: int


def _within_tolerances(alloc: AllocationResult, cfg: RotorFaultConfig, check_yaw: bool) -> bool:
    ok_3dof = (
        abs(alloc.thrust_error_n) <= cfg.thrust_tolerance_n
        and abs(alloc.roll_error_nm) <= cfg.moment_tolerance_nm
        and abs(alloc.pitch_error_nm) <= cfg.moment_tolerance_nm
    )
    if not ok_3dof:
        return False
    return abs(alloc.yaw_error_nm) <= cfg.yaw_tolerance_nm if check_yaw else True


def _attitude_error_norm(alloc: AllocationResult) -> float:
    return alloc.thrust_error_n**2 + alloc.roll_error_nm**2 + alloc.pitch_error_nm**2


def allocate_rotor_control(
    rotors: tuple[RotorSpec, ...],
    health_mask: tuple[float, ...] | list[float] | None,
    target: WrenchCommand,
    cfg: RotorFaultConfig = RotorFaultConfig(),
) -> ControlDecision:
    """Evaluate rotor health and select hover, spin-descent, or cutoff mode."""
    health = normalize_health_mask(rotors, health_mask)
    alloc4 = solve_bounded_allocation(rotors, health, target, cfg, include_yaw=True)
    avail = sum(r.max_thrust_n * h for r, h in zip(rotors, health) if h >= cfg.active_health_threshold)
    healthy_cnt = sum(1 for h in health if h >= cfg.active_health_threshold)
    margin = avail - target.thrust_n
    all_nom = all(h >= cfg.nominal_health_threshold for h in health)
    if all_nom:
        chosen = alloc4
        if not _within_tolerances(alloc4, cfg, check_yaw=False):
            alloc3 = solve_bounded_allocation(rotors, health, target, cfg, include_yaw=False)
            if _attitude_error_norm(alloc3) < _attitude_error_norm(alloc4):
                chosen = alloc3
        return ControlDecision(FlightControlMode.NOMINAL_HOVER, chosen, avail, margin, False, healthy_cnt)
    if _within_tolerances(alloc4, cfg, check_yaw=True):
        return ControlDecision(FlightControlMode.DEGRADED_HOVER, alloc4, avail, margin, False, healthy_cnt)
    descent_cmd = WrenchCommand(target.thrust_n * cfg.spin_descent_thrust_ratio, target.roll_nm, target.pitch_nm, 0.0)
    alloc3 = solve_bounded_allocation(rotors, health, descent_cmd, cfg, include_yaw=False)
    if alloc3.achieved_wrench.thrust_n > 0.0 and _within_tolerances(alloc3, cfg, check_yaw=False):
        return ControlDecision(FlightControlMode.CONTROLLED_SPIN_DESCENT, alloc3, avail, margin, True, healthy_cnt)
    zero_cmd = WrenchCommand(0.0, 0.0, 0.0, 0.0)
    cutoff = solve_bounded_allocation(rotors, [0.0] * len(rotors), zero_cmd, cfg, include_yaw=True)
    return ControlDecision(FlightControlMode.EMERGENCY_CUTOFF, cutoff, avail, margin, True, healthy_cnt)


@dataclass(frozen=True)
class ControllerStepReport:
    """Stateful rotor fault controller output with latched descent guard."""

    timestamp_s: float
    decision: ControlDecision
    descent_streak: int
    spin_descent_latched: bool


class RotorFaultController:
    """Stateful rotor loss allocator with chattering-resistant descent latch."""

    def __init__(self, rotors: tuple[RotorSpec, ...], cfg: RotorFaultConfig = RotorFaultConfig()) -> None:
        validate_rotor_fault_config(cfg)
        validate_rotor_specs(rotors)
        self._rotors = rotors
        self._cfg = cfg
        self._last_ts: float | None = None
        self._descent_streak = 0
        self._latched = False

    def reset(self) -> None:
        """Clear monotonic timestamp history and descent latch state."""
        self._last_ts = None
        self._descent_streak = 0
        self._latched = False
    def step(
        self,
        health_mask: tuple[float, ...] | list[float] | None,
        target: WrenchCommand,
        timestamp_s: float,
    ) -> ControllerStepReport:
        """Allocate rotor thrusts at `timestamp_s` and latch persistent descent modes."""
        if not math.isfinite(timestamp_s):
            raise ValueError("timestamp_s must be finite")
        if self._last_ts is not None and timestamp_s <= self._last_ts:
            raise ValueError("timestamp_s must strictly increase")
        decision = allocate_rotor_control(self._rotors, health_mask, target, self._cfg)
        is_descent = decision.mode in (FlightControlMode.CONTROLLED_SPIN_DESCENT, FlightControlMode.EMERGENCY_CUTOFF)
        self._descent_streak = self._descent_streak + 1 if is_descent else 0
        if self._descent_streak >= self._cfg.latch_confirm_steps:
            self._latched = True
        if self._latched and decision.mode in (FlightControlMode.NOMINAL_HOVER, FlightControlMode.DEGRADED_HOVER):
            descent_cmd = WrenchCommand(target.thrust_n * self._cfg.spin_descent_thrust_ratio, target.roll_nm, target.pitch_nm, 0.0)
            alloc3 = solve_bounded_allocation(self._rotors, health_mask, descent_cmd, self._cfg, include_yaw=False)
            decision = ControlDecision(FlightControlMode.CONTROLLED_SPIN_DESCENT, alloc3, decision.available_thrust_n, decision.thrust_margin_n, True, decision.healthy_rotor_count)
        self._last_ts = timestamp_s
        return ControllerStepReport(timestamp_s, decision, self._descent_streak, self._latched)
