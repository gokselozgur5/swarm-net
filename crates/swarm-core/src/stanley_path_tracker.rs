//! Nonlinear Stanley cross-track and heading-error steering controller.

use core::f64::consts::PI;

/// Configuration for the Stanley path tracker.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StanleyConfig {
    pub cross_track_gain: f64,
    pub softening_speed: f64,
    pub curvature_gain: f64,
    pub max_steer_rad: f64,
}

/// Validation and runtime errors for the Stanley path tracker.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StanleyError {
    NonFiniteInput,
    InvalidGain,
    InvalidMaxSteer,
}

/// Validate Stanley configuration parameters.
pub fn validate_stanley_config(cfg: &StanleyConfig) -> Result<(), StanleyError> {
    if !cfg.cross_track_gain.is_finite()
        || !cfg.softening_speed.is_finite()
        || !cfg.curvature_gain.is_finite()
        || !cfg.max_steer_rad.is_finite()
    {
        return Err(StanleyError::NonFiniteInput);
    }
    if cfg.cross_track_gain <= 0.0 || cfg.softening_speed <= 0.0 || cfg.curvature_gain < 0.0 {
        return Err(StanleyError::InvalidGain);
    }
    if cfg.max_steer_rad <= 0.0 || cfg.max_steer_rad > PI {
        return Err(StanleyError::InvalidMaxSteer);
    }
    Ok(())
}

/// Wrap an angle in radians to the symmetric range `[-PI, PI]`.
pub fn wrap_angle_rad(angle_rad: f64) -> f64 {
    let mut a = (angle_rad + PI).rem_euclid(2.0 * PI) - PI;
    if a == -PI && angle_rad > 0.0 {
        a = PI;
    }
    a
}

/// Compute clamped Stanley steering angle (radians).
///
/// Combines wrapped heading error, `atan2` cross-track error with low-speed
/// softening gain, and curvature feedforward.
pub fn compute_stanley_steer(
    cfg: &StanleyConfig,
    heading_error_rad: f64,
    cross_track_error_m: f64,
    speed_mps: f64,
    path_curvature_rad_per_m: f64,
) -> Result<f64, StanleyError> {
    validate_stanley_config(cfg)?;
    if !heading_error_rad.is_finite()
        || !cross_track_error_m.is_finite()
        || !speed_mps.is_finite()
        || !path_curvature_rad_per_m.is_finite()
    {
        return Err(StanleyError::NonFiniteInput);
    }
    let psi = wrap_angle_rad(heading_error_rad);
    let denom = speed_mps.abs() + cfg.softening_speed;
    let crosstrack_term = (cfg.cross_track_gain * cross_track_error_m).atan2(denom);
    let feedforward = cfg.curvature_gain * path_curvature_rad_per_m;
    let raw = psi + crosstrack_term + feedforward;
    Ok(raw.clamp(-cfg.max_steer_rad, cfg.max_steer_rad))
}
