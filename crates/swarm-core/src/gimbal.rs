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
}
