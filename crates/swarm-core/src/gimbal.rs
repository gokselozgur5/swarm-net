//! 3-axis gimbal stabilization and target-pointing primitives.

use crate::vec3::Vec3;

/// Euler angles (radians) for a 3-axis gimbal.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct GimbalAngles {
    pub roll_rad: f64,
    pub pitch_rad: f64,
    pub yaw_rad: f64,
}

/// Errors returned when validating a [`GimbalConfig`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GimbalConfigError {
    NonFiniteInput,
    InvalidConfig(&'static str),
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

impl GimbalConfig {
    /// Validates finite values and non-inverted mechanical angle bounds.
    pub fn validate(&self) -> Result<(), GimbalConfigError> {
        let vals = [
            self.max_roll_rad,
            self.min_pitch_rad,
            self.max_pitch_rad,
            self.max_yaw_rad,
            self.max_rate_rad_s,
        ];
        if vals.iter().any(|v| !v.is_finite()) {
            return Err(GimbalConfigError::NonFiniteInput);
        }
        if self.max_roll_rad < 0.0
            || self.max_yaw_rad < 0.0
            || self.min_pitch_rad > self.max_pitch_rad
        {
            return Err(GimbalConfigError::InvalidConfig(
                "invalid mechanical angle bounds",
            ));
        }
        Ok(())
    }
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
    pub fn new(config: GimbalConfig) -> Result<Self, GimbalConfigError> {
        config.validate()?;
        Ok(Self {
            config,
            current: GimbalAngles::default(),
        })
    }

    pub fn angles(&self) -> GimbalAngles {
        self.current
    }

    /// Clamps angles to mechanical limits.
    pub fn clamp_angles(&self, a: GimbalAngles) -> GimbalAngles {
        GimbalAngles {
            roll_rad: a
                .roll_rad
                .clamp(-self.config.max_roll_rad, self.config.max_roll_rad),
            pitch_rad: a
                .pitch_rad
                .clamp(self.config.min_pitch_rad, self.config.max_pitch_rad),
            yaw_rad: a
                .yaw_rad
                .clamp(-self.config.max_yaw_rad, self.config.max_yaw_rad),
        }
    }

    /// Advances gimbal angles toward `target` within `dt_s` respecting slew-rate and limits.
    pub fn step(&mut self, target: GimbalAngles, dt_s: f64) -> GimbalAngles {
        if dt_s <= 0.0
            || !dt_s.is_finite()
            || !target.roll_rad.is_finite()
            || !target.pitch_rad.is_finite()
            || !target.yaw_rad.is_finite()
        {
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
    let dx = target.x - origin.x;
    let dy = target.y - origin.y;
    let dz = target.z - origin.z;
    if !dx.is_finite() || !dy.is_finite() || !dz.is_finite() {
        return GimbalAngles::default();
    }
    let horiz = (dx * dx + dy * dy).sqrt();
    if horiz < 1e-9 && dz.abs() < 1e-9 {
        return GimbalAngles::default();
    }
    GimbalAngles {
        roll_rad: 0.0,
        pitch_rad: dz.atan2(horiz),
        yaw_rad: dy.atan2(dx),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_gimbal_clamps_limits() {
        let ctrl = GimbalController::new(GimbalConfig::default()).unwrap();
        let clamped = ctrl.clamp_angles(GimbalAngles {
            roll_rad: 3.0,
            pitch_rad: -3.0,
            yaw_rad: 5.0,
        });
        assert!((clamped.roll_rad - 0.785).abs() < 1e-9);
        assert!((clamped.pitch_rad - (-1.57)).abs() < 1e-9);
        assert!((clamped.yaw_rad - std::f64::consts::PI).abs() < 1e-9);
    }

    #[test]
    fn test_gimbal_slew_rate_step() {
        let mut ctrl = GimbalController::new(GimbalConfig::default()).unwrap();
        let out = ctrl.step(
            GimbalAngles {
                roll_rad: 0.0,
                pitch_rad: 0.5,
                yaw_rad: 1.0,
            },
            0.1,
        );
        assert!((out.pitch_rad - 0.2).abs() < 1e-9);
        assert!((out.yaw_rad - 0.2).abs() < 1e-9);
        let unchanged = ctrl.step(GimbalAngles::default(), 0.0);
        assert_eq!(unchanged, out);
    }

    #[test]
    fn test_point_at_target() {
        let a = point_at(Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 0.0));
        assert!((a.yaw_rad - 0.0).abs() < 1e-9);
        assert!((a.pitch_rad - (-std::f64::consts::FRAC_PI_4)).abs() < 1e-9);
        let zero = Vec3::new(0.0, 0.0, 0.0);
        assert_eq!(point_at(zero, zero), GimbalAngles::default());
    }

    #[test]
    fn test_gimbal_step_ignores_nan_target_and_recovers() {
        let mut ctrl = GimbalController::new(GimbalConfig::default()).unwrap();
        let init = ctrl.step(
            GimbalAngles {
                roll_rad: 0.0,
                pitch_rad: -0.1,
                yaw_rad: 0.1,
            },
            0.1,
        );
        assert!((init.pitch_rad - (-0.1)).abs() < 1e-9);

        let after_nan = ctrl.step(
            GimbalAngles {
                roll_rad: 0.0,
                pitch_rad: f64::NAN,
                yaw_rad: 0.1,
            },
            0.1,
        );
        assert_eq!(after_nan, init);

        let mut out = after_nan;
        for _ in 0..5 {
            out = ctrl.step(
                GimbalAngles {
                    roll_rad: 0.0,
                    pitch_rad: -0.3,
                    yaw_rad: 0.1,
                },
                10.0,
            );
        }
        assert!(out.pitch_rad.is_finite());
        assert!((out.pitch_rad - (-0.3)).abs() < 1e-9);
    }

    #[test]
    fn test_gimbal_rejects_invalid_config_bounds() {
        let invalid_configs = [
            GimbalConfig {
                min_pitch_rad: 0.5,
                max_pitch_rad: -1.5,
                ..Default::default()
            },
            GimbalConfig {
                max_roll_rad: -0.1,
                ..Default::default()
            },
            GimbalConfig {
                max_yaw_rad: -1.0,
                ..Default::default()
            },
            GimbalConfig {
                max_pitch_rad: f64::NAN,
                ..Default::default()
            },
            GimbalConfig {
                max_rate_rad_s: f64::NAN,
                ..Default::default()
            },
        ];
        for cfg in invalid_configs {
            assert!(GimbalController::new(cfg).is_err());
        }
    }

    #[test]
    fn point_at_non_finite_returns_default() {
        let nan_vec = Vec3::new(f64::NAN, 1.0, 2.0);
        let inf_vec = Vec3::new(f64::INFINITY, 0.0, 0.0);
        let zero = Vec3::default();
        assert_eq!(point_at(nan_vec, zero), GimbalAngles::default());
        assert_eq!(point_at(zero, nan_vec), GimbalAngles::default());
        assert_eq!(point_at(inf_vec, inf_vec), GimbalAngles::default());
    }
}
