//! 3-axis gimbal stabilization and target-pointing primitives.

use crate::vec3::Vec3;

/// Euler angles (radians) for a 3-axis gimbal.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct GimbalAngles {
    pub roll_rad: f64,
    pub pitch_rad: f64,
    pub yaw_rad: f64,
}

/// Mechanical limits and slew-rate configuration for a gimbal.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GimbalConfig {
    pub max_roll_rad: f64,
    pub min_pitch_rad: f64,
    pub max_pitch_rad: f64,
    pub max_yaw_rad: f64,
    pub max_rate_rad_s: f64,
}

impl Default for GimbalConfig {
    fn default() -> Self {
        Self {
            max_roll_rad: 0.785,
            min_pitch_rad: -1.57,
            max_pitch_rad: 0.52,
            max_yaw_rad: std::f64::consts::PI,
            max_rate_rad_s: 2.0,
        }
    }
}

/// Slew-rate limited and clamped 3-axis gimbal controller.
#[derive(Debug, Clone)]
pub struct GimbalController {
    config: GimbalConfig,
    current: GimbalAngles,
}

impl GimbalController {
    pub fn new(config: GimbalConfig) -> Self {
        Self { config, current: GimbalAngles::default() }
    }

    pub fn angles(&self) -> GimbalAngles {
        self.current
    }

    /// Clamps angles to mechanical limits.
    pub fn clamp_angles(&self, a: GimbalAngles) -> GimbalAngles {
        GimbalAngles {
            roll_rad: a.roll_rad.clamp(-self.config.max_roll_rad, self.config.max_roll_rad),
            pitch_rad: a.pitch_rad.clamp(self.config.min_pitch_rad, self.config.max_pitch_rad),
            yaw_rad: a.yaw_rad.clamp(-self.config.max_yaw_rad, self.config.max_yaw_rad),
        }
    }

    /// Advances gimbal angles toward `target` within `dt_s` respecting slew-rate and limits.
    pub fn step(&mut self, target: GimbalAngles, dt_s: f64) -> GimbalAngles {
        if dt_s <= 0.0 || !dt_s.is_finite() {
            return self.current;
        }
        let max_step = self.config.max_rate_rad_s.max(0.0) * dt_s;
        let clamped = self.clamp_angles(target);
        self.current = GimbalAngles {
            roll_rad: move_toward(self.current.roll_rad, clamped.roll_rad, max_step),
            pitch_rad: move_toward(self.current.pitch_rad, clamped.pitch_rad, max_step),
            yaw_rad: move_toward(self.current.yaw_rad, clamped.yaw_rad, max_step),
        };
        self.current
    }
}

fn move_toward(cur: f64, target: f64, max_delta: f64) -> f64 {
    let delta = target - cur;
    if delta.abs() <= max_delta {
        target
    } else {
        cur + delta.signum() * max_delta
    }
}

/// Computes desired gimbal pitch and yaw (roll = 0) to point from `origin` to `target`.
pub fn point_at(origin: Vec3, target: Vec3) -> GimbalAngles {
    let d = target - origin;
    let horiz = (d.x * d.x + d.y * d.y).sqrt();
    if horiz < 1e-9 && d.z.abs() < 1e-9 {
        return GimbalAngles::default();
    }
    GimbalAngles {
        roll_rad: 0.0,
        pitch_rad: d.z.atan2(horiz),
        yaw_rad: d.y.atan2(d.x),
    }
}
