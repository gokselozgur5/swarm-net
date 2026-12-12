//! 3-axis camera gimbal stabilization and ENU target-lock primitives.

use crate::vec3::Vec3;
use std::f64::consts::{FRAC_PI_2, PI, TAU};

/// Errors returned by gimbal stabilization and target-lock operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GimbalStabilizerError {
    NonFiniteInput,
    InvalidConfig(&'static str),
    InvalidDt,
    DegenerateTargetVector,
}

/// Euler angles (radians) in ENU/FLU convention: `roll` (+X), `pitch` (+up), `yaw` (+CCW from East).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct EulerAngles {
    pub roll_rad: f64,
    pub pitch_rad: f64,
    pub yaw_rad: f64,
}

impl EulerAngles {
    /// Creates and validates finite Euler angles.
    pub fn new(roll_rad: f64, pitch_rad: f64, yaw_rad: f64) -> Result<Self, GimbalStabilizerError> {
        let angles = Self {
            roll_rad,
            pitch_rad,
            yaw_rad,
        };
        angles.validate()?;
        Ok(angles)
    }

    /// Validates that all Euler angle components are finite.
    pub fn validate(&self) -> Result<(), GimbalStabilizerError> {
        ensure_finite3(self.roll_rad, self.pitch_rad, self.yaw_rad)
    }
}

/// Wraps an angle in radians into `[-PI, PI]`.
pub fn wrap_angle_rad(angle_rad: f64) -> f64 {
    let wrapped = (angle_rad + PI).rem_euclid(TAU) - PI;
    if wrapped == -PI && angle_rad > 0.0 {
        PI
    } else {
        wrapped
    }
}

fn ensure_finite3(a: f64, b: f64, c: f64) -> Result<(), GimbalStabilizerError> {
    if !a.is_finite() || !b.is_finite() || !c.is_finite() {
        return Err(GimbalStabilizerError::NonFiniteInput);
    }
    Ok(())
}

/// Mechanical limits, slew rates, and lock thresholds for 3-axis gimbal stabilization.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GimbalStabilizerConfig {
    pub max_roll_rad: f64,
    pub min_pitch_rad: f64,
    pub max_pitch_rad: f64,
    pub max_yaw_rad: f64,
    pub max_roll_rate_rad_s: f64,
    pub max_pitch_rate_rad_s: f64,
    pub max_yaw_rate_rad_s: f64,
    pub min_target_range_m: f64,
    pub lock_tolerance_rad: f64,
}

impl Default for GimbalStabilizerConfig {
    fn default() -> Self {
        Self {
            max_roll_rad: std::f64::consts::FRAC_PI_4,
            min_pitch_rad: -std::f64::consts::FRAC_PI_2,
            max_pitch_rad: std::f64::consts::FRAC_PI_6,
            max_yaw_rad: PI,
            max_roll_rate_rad_s: 3.0,
            max_pitch_rate_rad_s: 3.0,
            max_yaw_rate_rad_s: 3.0,
            min_target_range_m: 0.1,
            lock_tolerance_rad: 0.02,
        }
    }
}

impl GimbalStabilizerConfig {
    /// Validates mechanical angle limits, positive slew rates, and thresholds.
    pub fn validate(&self) -> Result<(), GimbalStabilizerError> {
        let vals = [
            self.max_roll_rad,
            self.min_pitch_rad,
            self.max_pitch_rad,
            self.max_yaw_rad,
            self.max_roll_rate_rad_s,
            self.max_pitch_rate_rad_s,
            self.max_yaw_rate_rad_s,
            self.min_target_range_m,
            self.lock_tolerance_rad,
        ];
        if vals.iter().any(|v| !v.is_finite()) {
            return Err(GimbalStabilizerError::NonFiniteInput);
        }
        if self.max_roll_rad <= 0.0
            || self.max_yaw_rad <= 0.0
            || self.min_pitch_rad >= self.max_pitch_rad
        {
            return Err(GimbalStabilizerError::InvalidConfig(
                "invalid mechanical angle bounds",
            ));
        }
        let rates = [
            self.max_roll_rate_rad_s,
            self.max_pitch_rate_rad_s,
            self.max_yaw_rate_rad_s,
        ];
        if rates.iter().any(|&r| r <= 0.0) {
            return Err(GimbalStabilizerError::InvalidConfig(
                "slew rates must be > 0",
            ));
        }
        if self.min_target_range_m <= 0.0 || self.lock_tolerance_rad <= 0.0 {
            return Err(GimbalStabilizerError::InvalidConfig(
                "thresholds must be > 0",
            ));
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy)]
struct Mat3([[f64; 3]; 3]);

impl Mat3 {
    fn from_euler(a: EulerAngles) -> Self {
        let (sr, cr) = a.roll_rad.sin_cos();
        let (sp, cp) = a.pitch_rad.sin_cos();
        let (sy, cy) = a.yaw_rad.sin_cos();
        // R_z(yaw) * R_y(-pitch) * R_x(roll): +pitch noses +X up toward +Z.
        Self([
            [cy * cp, -sy * cr - cy * sp * sr, sy * sr - cy * sp * cr],
            [sy * cp, cy * cr - sy * sp * sr, -cy * sr - sy * sp * cr],
            [sp, cp * sr, cp * cr],
        ])
    }

    fn transpose(self) -> Self {
        let m = self.0;
        Self([
            [m[0][0], m[1][0], m[2][0]],
            [m[0][1], m[1][1], m[2][1]],
            [m[0][2], m[1][2], m[2][2]],
        ])
    }

    fn mul(self, rhs: Self) -> Self {
        let (a, b) = (self.0, rhs.0);
        let mut out = [[0.0; 3]; 3];
        for i in 0..3 {
            for j in 0..3 {
                out[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
            }
        }
        Self(out)
    }
}

impl Mat3 {
    fn boresight_axis(self) -> Vec3 {
        Vec3::new(self.0[0][0], self.0[1][0], self.0[2][0])
    }

    fn to_euler(self) -> EulerAngles {
        let m = self.0;
        let sp = m[2][0].clamp(-1.0, 1.0);
        let pitch_rad = sp.asin();
        if (1.0 - sp.abs()) < 1e-9 {
            return EulerAngles {
                roll_rad: 0.0,
                pitch_rad: sp.signum() * FRAC_PI_2,
                yaw_rad: (-m[0][1]).atan2(m[1][1]),
            };
        }
        EulerAngles {
            roll_rad: m[2][1].atan2(m[2][2]),
            pitch_rad,
            yaw_rad: m[1][0].atan2(m[0][0]),
        }
    }
}

/// Computes world ENU look-at angles (`roll = 0`) from `platform` to `target`.
pub fn look_at_enu(
    platform: Vec3,
    target: Vec3,
    min_range_m: f64,
) -> Result<EulerAngles, GimbalStabilizerError> {
    ensure_finite3(platform.x, platform.y, platform.z)?;
    ensure_finite3(target.x, target.y, target.z)?;
    if !min_range_m.is_finite() || min_range_m <= 0.0 {
        return Err(GimbalStabilizerError::InvalidConfig(
            "min_range_m must be > 0",
        ));
    }
    let d = target.sub(platform);
    if d.norm() < min_range_m {
        return Err(GimbalStabilizerError::DegenerateTargetVector);
    }
    let horiz = d.x.hypot(d.y);
    let yaw_rad = if horiz < 1e-12 { 0.0 } else { d.y.atan2(d.x) };
    Ok(EulerAngles {
        roll_rad: 0.0,
        pitch_rad: d.z.atan2(horiz),
        yaw_rad,
    })
}

/// Returns the unit world ENU boresight vector for given body attitude and gimbal angles.
pub fn boresight_world_vector(
    body_attitude: EulerAngles,
    gimbal: EulerAngles,
) -> Result<Vec3, GimbalStabilizerError> {
    body_attitude.validate()?;
    gimbal.validate()?;
    Ok(Mat3::from_euler(body_attitude)
        .mul(Mat3::from_euler(gimbal))
        .boresight_axis())
}

/// Computes angular pointing error (radians) between gimbal boresight and a world ENU direction.
pub fn pointing_error_rad(
    body_attitude: EulerAngles,
    gimbal: EulerAngles,
    world_dir: Vec3,
) -> Result<f64, GimbalStabilizerError> {
    ensure_finite3(world_dir.x, world_dir.y, world_dir.z)?;
    let n = world_dir.norm();
    if n < 1e-12 {
        return Err(GimbalStabilizerError::DegenerateTargetVector);
    }
    let bore = boresight_world_vector(body_attitude, gimbal)?;
    Ok((bore.dot(world_dir.scale(1.0 / n))).clamp(-1.0, 1.0).acos())
}

/// Clamped gimbal angles paired with per-axis mechanical saturation flags.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ClampedAngles {
    pub angles: EulerAngles,
    pub roll_saturated: bool,
    pub pitch_saturated: bool,
    pub yaw_saturated: bool,
}

/// Compensates `body_attitude` to achieve `desired_world` orientation in the ENU frame.
pub fn compensate_attitude(
    body_attitude: EulerAngles,
    desired_world: EulerAngles,
) -> Result<EulerAngles, GimbalStabilizerError> {
    body_attitude.validate()?;
    desired_world.validate()?;
    let r_bg = Mat3::from_euler(body_attitude)
        .transpose()
        .mul(Mat3::from_euler(desired_world));
    let mut g = r_bg.to_euler();
    g.roll_rad = wrap_angle_rad(g.roll_rad);
    g.yaw_rad = wrap_angle_rad(g.yaw_rad);
    Ok(g)
}

/// Clamps gimbal angles to configured mechanical limits and reports axis saturation.
pub fn clamp_gimbal_angles(
    angles: EulerAngles,
    cfg: &GimbalStabilizerConfig,
) -> Result<ClampedAngles, GimbalStabilizerError> {
    angles.validate()?;
    cfg.validate()?;
    let roll_in = wrap_angle_rad(angles.roll_rad);
    let pitch_in = wrap_angle_rad(angles.pitch_rad);
    let yaw_in = wrap_angle_rad(angles.yaw_rad);
    let roll_rad = roll_in.clamp(-cfg.max_roll_rad, cfg.max_roll_rad);
    let pitch_rad = pitch_in.clamp(cfg.min_pitch_rad, cfg.max_pitch_rad);
    let yaw_rad = yaw_in.clamp(-cfg.max_yaw_rad, cfg.max_yaw_rad);
    Ok(ClampedAngles {
        angles: EulerAngles {
            roll_rad,
            pitch_rad,
            yaw_rad,
        },
        roll_saturated: (roll_in - roll_rad).abs() > 1e-12,
        pitch_saturated: (pitch_in - pitch_rad).abs() > 1e-12,
        yaw_saturated: (yaw_in - yaw_rad).abs() > 1e-12,
    })
}

/// Output command and lock telemetry produced by a gimbal stabilization step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GimbalCommand {
    pub angles: EulerAngles,
    pub desired_gimbal: EulerAngles,
    pub desired_world: EulerAngles,
    pub pointing_error_rad: f64,
    pub roll_saturated: bool,
    pub pitch_saturated: bool,
    pub yaw_saturated: bool,
    pub slew_limited: bool,
    pub is_locked: bool,
}

fn slew_axis(cur: f64, target: f64, max_step: f64) -> (f64, bool) {
    let delta = target - cur;
    if delta.abs() <= max_step {
        (target, false)
    } else {
        (cur + delta.signum() * max_step, true)
    }
}

fn slew_yaw(cur: f64, target: f64, max_step: f64, max_yaw_rad: f64) -> (f64, bool) {
    if max_yaw_rad >= PI - 1e-9 {
        let delta = wrap_angle_rad(target - cur);
        if delta.abs() <= max_step {
            (wrap_angle_rad(target), false)
        } else {
            (wrap_angle_rad(cur + delta.signum() * max_step), true)
        }
    } else {
        slew_axis(cur, target, max_step)
    }
}

/// Stateful 3-axis gimbal stabilizer with attitude compensation, slew limiting, and target lock.
#[derive(Debug, Clone)]
pub struct GimbalStabilizer {
    config: GimbalStabilizerConfig,
    current: EulerAngles,
}

impl GimbalStabilizer {
    /// Creates a new gimbal stabilizer starting at neutral body-aligned angles.
    pub fn new(config: GimbalStabilizerConfig) -> Result<Self, GimbalStabilizerError> {
        Self::with_initial_angles(config, EulerAngles::default())
    }

    /// Creates a gimbal stabilizer starting from clamped initial gimbal angles.
    pub fn with_initial_angles(
        config: GimbalStabilizerConfig,
        initial: EulerAngles,
    ) -> Result<Self, GimbalStabilizerError> {
        let clamped = clamp_gimbal_angles(initial, &config)?;
        Ok(Self {
            config,
            current: clamped.angles,
        })
    }

    /// Returns the active stabilizer configuration.
    pub fn config(&self) -> GimbalStabilizerConfig {
        self.config
    }

    /// Returns the current body-relative gimbal Euler angles (radians).
    pub fn current_angles(&self) -> EulerAngles {
        self.current
    }

    /// Resets gimbal angles to neutral `(0, 0, 0)`.
    pub fn reset(&mut self) {
        self.current = EulerAngles::default();
    }

    /// Advances gimbal stabilization toward a desired world ENU orientation over `dt_s` seconds.
    pub fn step_world_angles(
        &mut self,
        body_attitude: EulerAngles,
        desired_world: EulerAngles,
        dt_s: f64,
    ) -> Result<GimbalCommand, GimbalStabilizerError> {
        if !dt_s.is_finite() || dt_s <= 0.0 {
            return Err(GimbalStabilizerError::InvalidDt);
        }
        let desired_gimbal = compensate_attitude(body_attitude, desired_world)?;
        let c = clamp_gimbal_angles(desired_gimbal, &self.config)?;
        let (roll_rad, r_lim) = slew_axis(
            self.current.roll_rad,
            c.angles.roll_rad,
            self.config.max_roll_rate_rad_s * dt_s,
        );
        let (pitch_rad, p_lim) = slew_axis(
            self.current.pitch_rad,
            c.angles.pitch_rad,
            self.config.max_pitch_rate_rad_s * dt_s,
        );
        let (yaw_rad, y_lim) = slew_yaw(
            self.current.yaw_rad,
            c.angles.yaw_rad,
            self.config.max_yaw_rate_rad_s * dt_s,
            self.config.max_yaw_rad,
        );
        self.current = EulerAngles {
            roll_rad,
            pitch_rad,
            yaw_rad,
        };
        let err = pointing_error_rad(
            body_attitude,
            self.current,
            Mat3::from_euler(desired_world).boresight_axis(),
        )?;
        Ok(GimbalCommand {
            angles: self.current,
            desired_gimbal,
            desired_world,
            pointing_error_rad: err,
            roll_saturated: c.roll_saturated,
            pitch_saturated: c.pitch_saturated,
            yaw_saturated: c.yaw_saturated,
            slew_limited: r_lim || p_lim || y_lim,
            is_locked: err <= self.config.lock_tolerance_rad,
        })
    }

    /// Computes ENU target look-at angles from `platform_enu` to `target_enu` and steps stabilization.
    pub fn step_target_enu(
        &mut self,
        platform_enu: Vec3,
        body_attitude: EulerAngles,
        target_enu: Vec3,
        dt_s: f64,
    ) -> Result<GimbalCommand, GimbalStabilizerError> {
        let desired_world = look_at_enu(platform_enu, target_enu, self.config.min_target_range_m)?;
        self.step_world_angles(body_attitude, desired_world, dt_s)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::FRAC_PI_4;

    #[test]
    fn validation_rejects_non_finite_and_invalid_bounds() {
        assert_eq!(
            EulerAngles::new(f64::NAN, 0.0, 0.0),
            Err(GimbalStabilizerError::NonFiniteInput)
        );
        let bad_cfg = GimbalStabilizerConfig {
            min_pitch_rad: 0.5,
            max_pitch_rad: -0.5,
            ..Default::default()
        };
        assert!(matches!(
            GimbalStabilizer::new(bad_cfg),
            Err(GimbalStabilizerError::InvalidConfig(_))
        ));
        let p = Vec3::new(1.0, 2.0, 3.0);
        assert_eq!(
            look_at_enu(p, p, 0.1),
            Err(GimbalStabilizerError::DegenerateTargetVector)
        );
        let mut g = GimbalStabilizer::new(GimbalStabilizerConfig::default()).unwrap();
        assert_eq!(
            g.step_world_angles(EulerAngles::default(), EulerAngles::default(), 0.0),
            Err(GimbalStabilizerError::InvalidDt)
        );
    }

    #[test]
    fn look_at_enu_covers_cardinal_and_elevated_targets() {
        let origin = Vec3::new(10.0, 20.0, 100.0);
        let east = look_at_enu(origin, Vec3::new(20.0, 20.0, 100.0), 0.1).unwrap();
        assert!(east.yaw_rad.abs() < 1e-9 && east.pitch_rad.abs() < 1e-9);
        let north_down = look_at_enu(origin, Vec3::new(10.0, 30.0, 90.0), 0.1).unwrap();
        assert!((north_down.yaw_rad - FRAC_PI_2).abs() < 1e-9);
        assert!((north_down.pitch_rad - (-FRAC_PI_4)).abs() < 1e-9);
    }

    #[test]
    fn compensate_attitude_and_nadir_preserve_world_boresight() {
        let body = EulerAngles {
            roll_rad: 0.25,
            pitch_rad: -0.18,
            yaw_rad: 1.1,
        };
        let target =
            look_at_enu(Vec3::new(0.0, 0.0, 50.0), Vec3::new(-40.0, 30.0, 10.0), 0.1).unwrap();
        let gimbal = compensate_attitude(body, target).unwrap();
        let dir = Vec3::new(-40.0, 30.0, -40.0);
        assert!(pointing_error_rad(body, gimbal, dir).unwrap() < 1e-9);
        let nadir = EulerAngles {
            roll_rad: 0.0,
            pitch_rad: -FRAC_PI_2,
            yaw_rad: 0.4,
        };
        let nadir_gimbal = compensate_attitude(
            EulerAngles {
                roll_rad: 0.1,
                pitch_rad: -0.1,
                yaw_rad: 0.7,
            },
            nadir,
        )
        .unwrap();
        assert!(
            pointing_error_rad(
                EulerAngles {
                    roll_rad: 0.1,
                    pitch_rad: -0.1,
                    yaw_rad: 0.7
                },
                nadir_gimbal,
                Vec3::new(0.0, 0.0, -1.0)
            )
            .unwrap()
                < 1e-9
        );
    }

    #[test]
    fn clamp_reports_mechanical_saturation_flags() {
        let cfg = GimbalStabilizerConfig {
            max_yaw_rad: 2.0,
            ..Default::default()
        };
        let c = clamp_gimbal_angles(
            EulerAngles {
                roll_rad: 1.5,
                pitch_rad: -2.0,
                yaw_rad: -2.5,
            },
            &cfg,
        )
        .unwrap();
        assert!(c.roll_saturated && c.pitch_saturated && c.yaw_saturated);
        assert!((c.angles.roll_rad - cfg.max_roll_rad).abs() < 1e-9);
        assert!((c.angles.pitch_rad - cfg.min_pitch_rad).abs() < 1e-9);
        assert!((c.angles.yaw_rad + 2.0).abs() < 1e-9);
    }

    #[test]
    fn slew_rate_limits_and_converges_to_target_lock() {
        let mut g = GimbalStabilizer::new(GimbalStabilizerConfig::default()).unwrap();
        let platform = Vec3::new(0.0, 0.0, 50.0);
        let target = Vec3::new(50.0, 50.0, 0.0);
        let body = EulerAngles {
            roll_rad: 0.15,
            pitch_rad: 0.1,
            yaw_rad: 0.2,
        };
        let first = g.step_target_enu(platform, body, target, 0.1).unwrap();
        assert!(first.slew_limited && !first.is_locked);
        assert!(first.angles.yaw_rad <= 0.300001);
        let mut last = first;
        for _ in 0..10 {
            last = g.step_target_enu(platform, body, target, 0.1).unwrap();
        }
        assert!(last.is_locked && !last.slew_limited && last.pointing_error_rad < 1e-9);
    }

    #[test]
    fn yaw_slew_takes_shortest_path_across_pi_and_resets() {
        let mut g = GimbalStabilizer::with_initial_angles(
            GimbalStabilizerConfig::default(),
            EulerAngles {
                roll_rad: 0.0,
                pitch_rad: 0.0,
                yaw_rad: 3.0,
            },
        )
        .unwrap();
        let cmd = g
            .step_world_angles(
                EulerAngles::default(),
                EulerAngles {
                    roll_rad: 0.0,
                    pitch_rad: 0.0,
                    yaw_rad: -3.0,
                },
                0.05,
            )
            .unwrap();
        assert!(cmd.slew_limited && cmd.angles.yaw_rad < -3.0);
        let locked = g
            .step_world_angles(
                EulerAngles::default(),
                EulerAngles {
                    roll_rad: 0.0,
                    pitch_rad: 0.0,
                    yaw_rad: -3.0,
                },
                0.1,
            )
            .unwrap();
        assert!(locked.is_locked && (locked.angles.yaw_rad + 3.0).abs() < 1e-9);
        g.reset();
        assert_eq!(g.current_angles(), EulerAngles::default());
    }

    #[test]
    fn near_vertical_pitch_keeps_roll() {
        let pitch = (1.0 - 5e-10_f64).asin();
        let desired = EulerAngles {
            roll_rad: 0.4,
            pitch_rad: pitch,
            yaw_rad: 0.2,
        };
        let body = EulerAngles {
            roll_rad: 0.0,
            pitch_rad: 0.0,
            yaw_rad: 0.0,
        };
        let got = compensate_attitude(body, desired).unwrap();
        assert!((got.roll_rad - 0.4).abs() < 1e-9);
        assert!((got.pitch_rad - pitch).abs() < 1e-9);
        assert!((got.yaw_rad - 0.2).abs() < 1e-9);
    }
}
