"""3-axis camera gimbal stabilization and ENU target-lock controller."""

from __future__ import annotations

from dataclasses import dataclass
import math

from swarm_net.models import Vec3

_EPS = 1e-9
Mat3 = tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]


def _require_finite(value: float, name: str) -> None:
    if not math.isfinite(value):
        raise ValueError(f"{name} must be finite")


def wrap_angle_rad(angle_rad: float) -> float:
    """Wrap finite angle in radians into [-pi, pi)."""
    _require_finite(angle_rad, "angle_rad")
    if -math.pi <= angle_rad < math.pi:
        return angle_rad
    wrapped = ((angle_rad + math.pi) % (2.0 * math.pi)) - math.pi
    if wrapped >= math.pi:
        wrapped -= 2.0 * math.pi
    return wrapped


def shortest_angle_diff_rad(target_rad: float, current_rad: float) -> float:
    """Return signed shortest angular difference (target - current) in [-pi, pi)."""
    _require_finite(target_rad, "target_rad")
    _require_finite(current_rad, "current_rad")
    return wrap_angle_rad(target_rad - current_rad)


def clamp_with_flag(value: float, low: float, high: float) -> tuple[float, bool]:
    """Clamp finite value to [low, high] and report whether clamping occurred."""
    _require_finite(value, "value")
    if not math.isfinite(low) or not math.isfinite(high):
        raise ValueError("clamp bounds must be finite")
    if low > high:
        raise ValueError("Require low <= high")
    if value < low:
        return low, True
    if value > high:
        return high, True
    return value, False


@dataclass(frozen=True)
class BodyAttitude:
    """UAV body Euler attitude (roll, pitch elevation, yaw) in radians."""

    roll_rad: float = 0.0
    pitch_rad: float = 0.0
    yaw_rad: float = 0.0

    def __post_init__(self) -> None:
        _require_finite(self.roll_rad, "roll_rad")
        _require_finite(self.pitch_rad, "pitch_rad")
        _require_finite(self.yaw_rad, "yaw_rad")


@dataclass(frozen=True)
class GimbalAngles:
    """3-axis gimbal orientation (roll, pitch elevation, yaw) in radians."""

    roll_rad: float = 0.0
    pitch_rad: float = 0.0
    yaw_rad: float = 0.0

    def __post_init__(self) -> None:
        _require_finite(self.roll_rad, "roll_rad")
        _require_finite(self.pitch_rad, "pitch_rad")
        _require_finite(self.yaw_rad, "yaw_rad")


@dataclass(frozen=True)
class EnuLookAt:
    """Target look-at azimuth, elevation pitch, and slant range in ENU."""

    yaw_rad: float
    pitch_rad: float
    range_m: float


def _validate_bounds(low: float, high: float, name: str) -> None:
    _require_finite(low, f"min_{name}")
    _require_finite(high, f"max_{name}")
    if low > high:
        raise ValueError(f"Require min_{name} <= max_{name}")


@dataclass(frozen=True)
class GimbalLimits:
    """Mechanical stop limits, slew rates, and lock threshold for a 3-axis gimbal."""

    min_roll_rad: float = -math.radians(45.0)
    max_roll_rad: float = math.radians(45.0)
    min_pitch_rad: float = -math.radians(90.0)
    max_pitch_rad: float = math.radians(35.0)
    min_yaw_rad: float = -math.pi
    max_yaw_rad: float = math.pi
    max_roll_rate_rad_s: float = math.radians(120.0)
    max_pitch_rate_rad_s: float = math.radians(90.0)
    max_yaw_rate_rad_s: float = math.radians(150.0)
    continuous_yaw: bool = False
    lock_tolerance_rad: float = math.radians(1.0)

    def __post_init__(self) -> None:
        _validate_bounds(self.min_roll_rad, self.max_roll_rad, "roll_rad")
        _validate_bounds(self.min_pitch_rad, self.max_pitch_rad, "pitch_rad")
        _validate_bounds(self.min_yaw_rad, self.max_yaw_rad, "yaw_rad")
        for attr in ("max_roll_rate_rad_s", "max_pitch_rate_rad_s", "max_yaw_rate_rad_s", "lock_tolerance_rad"):
            val = getattr(self, attr)
            _require_finite(val, attr)
            if val <= 0.0:
                raise ValueError(f"{attr} must be positive")


@dataclass(frozen=True)
class StabilizerStep:
    """Telemetry snapshot emitted by one gimbal stabilization step."""

    angles: GimbalAngles
    world_pointing: GimbalAngles
    target_angles_body: GimbalAngles
    clamped_axes: tuple[bool, bool, bool]
    rate_limited: bool
    pointing_error_rad: float
    locked: bool


def _euler_to_matrix(roll_rad: float, pitch_rad: float, yaw_rad: float) -> Mat3:
    """Build ZYX rotation matrix with positive pitch as nose-up elevation."""
    cr, sr = math.cos(roll_rad), math.sin(roll_rad)
    cp, sp = math.cos(pitch_rad), math.sin(pitch_rad)
    cy, sy = math.cos(yaw_rad), math.sin(yaw_rad)
    return (
        (cy * cp, -cy * sp * sr - sy * cr, -cy * sp * cr + sy * sr),
        (sy * cp, -sy * sp * sr + cy * cr, -sy * sp * cr - cy * sr),
        (sp, cp * sr, cp * cr),
    )


def _matrix_to_euler(rot: Mat3) -> tuple[float, float, float]:
    """Extract (roll_rad, pitch_rad, yaw_rad) from ZYX-elevation rotation matrix."""
    sp = max(-1.0, min(1.0, rot[2][0]))
    pitch = math.asin(sp)
    if abs(math.cos(pitch)) > 1e-7:
        roll = math.atan2(rot[2][1], rot[2][2])
        yaw = math.atan2(rot[1][0], rot[0][0])
    else:
        roll = 0.0
        yaw = math.atan2(-rot[0][1], rot[1][1])
    return wrap_angle_rad(roll), pitch, wrap_angle_rad(yaw)


def _mat_mul(a: Mat3, b: Mat3) -> Mat3:
    """Return 3x3 matrix product A @ B."""
    return tuple(
        tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3))
        for i in range(3)
    )  # type: ignore[return-value]


def _mat_t_mul(a: Mat3, b: Mat3) -> Mat3:
    """Return 3x3 matrix product A^T @ B."""
    return tuple(
        tuple(sum(a[k][i] * b[k][j] for k in range(3)) for j in range(3))
        for i in range(3)
    )  # type: ignore[return-value]


def compute_enu_look_at(gimbal_pos: Vec3, target_pos: Vec3) -> EnuLookAt:
    """Compute world ENU azimuth yaw, elevation pitch, and range from gimbal to target."""
    for val, name in (
        (gimbal_pos.x, "gimbal_pos.x"), (gimbal_pos.y, "gimbal_pos.y"), (gimbal_pos.z, "gimbal_pos.z"),
        (target_pos.x, "target_pos.x"), (target_pos.y, "target_pos.y"), (target_pos.z, "target_pos.z"),
    ):
        _require_finite(val, name)
    dx, dy, dz = target_pos.x - gimbal_pos.x, target_pos.y - gimbal_pos.y, target_pos.z - gimbal_pos.z
    horiz = math.hypot(dx, dy)
    range_m = math.hypot(horiz, dz)
    if range_m <= _EPS:
        raise ValueError("gimbal_pos and target_pos must be distinct")
    if 0.0 < horiz <= _EPS:
        raise ValueError("horizontal span must exceed 1e-9")
    yaw = wrap_angle_rad(math.atan2(dy, dx)) if horiz > _EPS else 0.0
    return EnuLookAt(yaw_rad=yaw, pitch_rad=math.atan2(dz, horiz), range_m=range_m)


def compensate_body_attitude(body: BodyAttitude, desired_world: GimbalAngles) -> GimbalAngles:
    """Transform desired world pointing angles into body-relative gimbal angles."""
    r_body = _euler_to_matrix(body.roll_rad, body.pitch_rad, body.yaw_rad)
    r_world = _euler_to_matrix(desired_world.roll_rad, desired_world.pitch_rad, desired_world.yaw_rad)
    roll_b, pitch_b, yaw_b = _matrix_to_euler(_mat_t_mul(r_body, r_world))
    return GimbalAngles(roll_rad=roll_b, pitch_rad=pitch_b, yaw_rad=yaw_b)


def body_to_world_pointing(body: BodyAttitude, gimbal_body: GimbalAngles) -> GimbalAngles:
    """Recover world ENU pointing angles from body attitude and body-relative gimbal angles."""
    r_body = _euler_to_matrix(body.roll_rad, body.pitch_rad, body.yaw_rad)
    r_gimbal = _euler_to_matrix(gimbal_body.roll_rad, gimbal_body.pitch_rad, gimbal_body.yaw_rad)
    roll_w, pitch_w, yaw_w = _matrix_to_euler(_mat_mul(r_body, r_gimbal))
    return GimbalAngles(roll_rad=roll_w, pitch_rad=pitch_w, yaw_rad=yaw_w)


def boresight_error_rad(actual_world: GimbalAngles, desired_world: GimbalAngles) -> float:
    """Return 3D angular separation in radians between actual and desired boresight vectors."""
    ca, cb = math.cos(actual_world.pitch_rad), math.cos(desired_world.pitch_rad)
    ux, uy, uz = ca * math.cos(actual_world.yaw_rad), ca * math.sin(actual_world.yaw_rad), math.sin(actual_world.pitch_rad)
    vx, vy, vz = cb * math.cos(desired_world.yaw_rad), cb * math.sin(desired_world.yaw_rad), math.sin(desired_world.pitch_rad)
    diff_norm = math.sqrt((ux - vx) ** 2 + (uy - vy) ** 2 + (uz - vz) ** 2)
    sum_norm = math.sqrt((ux + vx) ** 2 + (uy + vy) ** 2 + (uz + vz) ** 2)
    return 2.0 * math.atan2(diff_norm, sum_norm)


def clamp_gimbal_angles(
    angles: GimbalAngles, limits: GimbalLimits
) -> tuple[GimbalAngles, tuple[bool, bool, bool]]:
    """Clamp gimbal angles to mechanical limits and return per-axis clamp flags."""
    roll, c_roll = clamp_with_flag(angles.roll_rad, limits.min_roll_rad, limits.max_roll_rad)
    pitch, c_pitch = clamp_with_flag(angles.pitch_rad, limits.min_pitch_rad, limits.max_pitch_rad)
    if limits.continuous_yaw:
        yaw, c_yaw = wrap_angle_rad(angles.yaw_rad), False
    else:
        yaw, c_yaw = clamp_with_flag(angles.yaw_rad, limits.min_yaw_rad, limits.max_yaw_rad)
    return GimbalAngles(roll_rad=roll, pitch_rad=pitch, yaw_rad=yaw), (c_roll, c_pitch, c_yaw)


def step_slew_axis(
    current: float, target: float, max_rate_rad_s: float, dt: float, wrap_shortest: bool = False
) -> tuple[float, bool]:
    """Advance one axis toward target respecting maximum slew rate over dt seconds."""
    delta = shortest_angle_diff_rad(target, current) if wrap_shortest else (target - current)
    max_step = max_rate_rad_s * dt
    if max_step < abs(delta) <= max_step + _EPS:
        raise ValueError("slew step must exceed the rate limit")
    if abs(delta) > max_step + _EPS:
        nxt = current + math.copysign(max_step, delta)
        return (wrap_angle_rad(nxt) if wrap_shortest else nxt), True
    nxt = current + delta
    return (wrap_angle_rad(nxt) if wrap_shortest else nxt), False


def apply_slew_and_limits(
    current: GimbalAngles, target: GimbalAngles, limits: GimbalLimits, dt: float
) -> tuple[GimbalAngles, tuple[bool, bool, bool], bool]:
    """Clamp target to mechanical stops and slew from current over dt seconds."""
    _require_finite(dt, "dt")
    if dt < 0.0:
        raise ValueError("dt must be non-negative")
    safe_target, clamped = clamp_gimbal_angles(target, limits)
    roll, r_lim = step_slew_axis(current.roll_rad, safe_target.roll_rad, limits.max_roll_rate_rad_s, dt)
    pitch, p_lim = step_slew_axis(current.pitch_rad, safe_target.pitch_rad, limits.max_pitch_rate_rad_s, dt)
    yaw, y_lim = step_slew_axis(
        current.yaw_rad, safe_target.yaw_rad, limits.max_yaw_rate_rad_s, dt, wrap_shortest=limits.continuous_yaw
    )
    final_angles, final_clamped = clamp_gimbal_angles(GimbalAngles(roll, pitch, yaw), limits)
    merged_clamped = (clamped[0] or final_clamped[0], clamped[1] or final_clamped[1], clamped[2] or final_clamped[2])
    return final_angles, merged_clamped, (r_lim or p_lim or y_lim)


class GimbalStabilizer:
    """Stateful 3-axis camera gimbal stabilizer with ENU target lock."""

    def __init__(
        self, limits: GimbalLimits | None = None, initial_angles: GimbalAngles | None = None
    ) -> None:
        self.limits = limits or GimbalLimits()
        self.angles, _ = clamp_gimbal_angles(initial_angles or GimbalAngles(), self.limits)

    def reset(self, angles: GimbalAngles | None = None) -> GimbalAngles:
        """Reset gimbal mechanical angles inside configured limits."""
        self.angles, _ = clamp_gimbal_angles(angles or GimbalAngles(), self.limits)
        return self.angles

    def step_world_angles(
        self, dt: float, body: BodyAttitude, desired_world: GimbalAngles
    ) -> StabilizerStep:
        """Compensate body attitude, apply slew and mechanical limits, and step."""
        target_body = compensate_body_attitude(body, desired_world)
        new_angles, clamped_axes, rate_limited = apply_slew_and_limits(
            self.angles, target_body, self.limits, dt
        )
        self.angles = new_angles
        world = body_to_world_pointing(body, new_angles)
        err = boresight_error_rad(world, desired_world)
        return StabilizerStep(
            angles=new_angles,
            world_pointing=world,
            target_angles_body=target_body,
            clamped_axes=clamped_axes,
            rate_limited=rate_limited,
            pointing_error_rad=err,
            locked=err <= self.limits.lock_tolerance_rad,
        )

    def stabilize_horizon(
        self,
        dt: float,
        body: BodyAttitude,
        desired_yaw_world_rad: float | None = None,
        desired_pitch_world_rad: float = 0.0,
    ) -> StabilizerStep:
        """Keep camera horizon level while holding world yaw and pitch."""
        yaw = body.yaw_rad if desired_yaw_world_rad is None else desired_yaw_world_rad
        return self.step_world_angles(
            dt, body, GimbalAngles(roll_rad=0.0, pitch_rad=desired_pitch_world_rad, yaw_rad=yaw)
        )

    def track_target(
        self, dt: float, body: BodyAttitude, gimbal_pos: Vec3, target_pos: Vec3
    ) -> StabilizerStep:
        """Lock camera boresight onto a 3D ENU target position."""
        look = compute_enu_look_at(gimbal_pos, target_pos)
        return self.step_world_angles(
            dt, body, GimbalAngles(roll_rad=0.0, pitch_rad=look.pitch_rad, yaw_rad=look.yaw_rad)
        )
