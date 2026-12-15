"""3-axis camera gimbal target lock and stabilization."""

from dataclasses import dataclass
import math


def wrap_angle(angle_rad: float) -> float:
    """Wrap angle in radians to [-pi, pi]."""
    if not math.isfinite(angle_rad):
        raise ValueError("angle_rad must be finite")
    if -math.pi <= angle_rad < math.pi:
        return float(angle_rad)
    return (angle_rad + math.pi) % (2.0 * math.pi) - math.pi


def clamp(value: float, low: float, high: float) -> float:
    """Clamp value to [low, high]."""
    if not (math.isfinite(value) and math.isfinite(low) and math.isfinite(high)):
        raise ValueError("clamp bounds must be finite")
    return max(low, min(high, value))


@dataclass(frozen=True)
class GimbalConfig:
    """Configuration limits and gains for a 3-axis gimbal."""

    max_roll_rad: float = math.radians(35.0)
    max_pitch_rad: float = math.radians(85.0)
    max_yaw_rate_rad_s: float = math.radians(120.0)
    max_tilt_rate_rad_s: float = math.radians(90.0)
    kp_stabilize: float = 4.0
    kp_track: float = 3.5


@dataclass
class GimbalState:
    """Current 3-axis gimbal joint angles relative to the airframe in radians."""

    roll_rad: float = 0.0
    pitch_rad: float = 0.0
    yaw_rad: float = 0.0


class GimbalController:
    """3-axis camera gimbal controller for stabilization and target lock."""

    def __init__(self, config: GimbalConfig | None = None) -> None:
        self.config = config or GimbalConfig()
        self.state = GimbalState()

    def compute_target_angles(
        self, gimbal_pos: tuple[float, float, float], target_pos: tuple[float, float, float]
    ) -> tuple[float, float]:
        """Return desired (yaw_rad, pitch_rad) to point at target_pos."""
        if not all(math.isfinite(v) for v in (*gimbal_pos, *target_pos)):
            return wrap_angle(self.state.yaw_rad), clamp(
                self.state.pitch_rad, -self.config.max_pitch_rad, self.config.max_pitch_rad
            )
        dx = target_pos[0] - gimbal_pos[0]
        dy = target_pos[1] - gimbal_pos[1]
        dz = target_pos[2] - gimbal_pos[2]
        horiz_dist = math.hypot(dx, dy)
        if 0.0 < horiz_dist <= 1e-6:
            raise ValueError("horizontal distance must exceed 1e-6")
        yaw = math.atan2(dy, dx) if horiz_dist > 1e-6 else self.state.yaw_rad
        if horiz_dist == 0.0 and 0.0 < abs(dz) <= 1e-6:
            raise ValueError("vertical distance must exceed 1e-6")
        pitch = math.atan2(dz, horiz_dist) if (horiz_dist > 1e-6 or abs(dz) > 1e-6) else 0.0
        return wrap_angle(yaw), clamp(pitch, -self.config.max_pitch_rad, self.config.max_pitch_rad)

    def step(
        self,
        dt: float,
        body_roll_rad: float,
        body_pitch_rad: float,
        desired_yaw_rad: float | None = None,
        desired_pitch_rad: float | None = None,
    ) -> GimbalState:
        """Advance gimbal stabilization and optional target lock by dt seconds."""
        if not (math.isfinite(dt) and dt > 0.0 and math.isfinite(body_roll_rad) and math.isfinite(body_pitch_rad)):
            return self.state
        if (desired_yaw_rad is not None and not math.isfinite(desired_yaw_rad)) or (
            desired_pitch_rad is not None and not math.isfinite(desired_pitch_rad)
        ):
            return self.state
        target_roll = clamp(-body_roll_rad, -self.config.max_roll_rad, self.config.max_roll_rad)
        base_pitch = desired_pitch_rad - body_pitch_rad if desired_pitch_rad is not None else -body_pitch_rad
        target_pitch = clamp(base_pitch, -self.config.max_pitch_rad, self.config.max_pitch_rad)
        max_tilt = self.config.max_tilt_rate_rad_s * dt
        max_yaw = self.config.max_yaw_rate_rad_s * dt
        self.state.roll_rad += clamp(self.config.kp_stabilize * (target_roll - self.state.roll_rad) * dt, -max_tilt, max_tilt)
        self.state.pitch_rad += clamp(self.config.kp_track * (target_pitch - self.state.pitch_rad) * dt, -max_tilt, max_tilt)
        if desired_yaw_rad is not None:
            yaw_err = wrap_angle(desired_yaw_rad - self.state.yaw_rad)
            self.state.yaw_rad = wrap_angle(self.state.yaw_rad + clamp(self.config.kp_track * yaw_err * dt, -max_yaw, max_yaw))
        return self.state
