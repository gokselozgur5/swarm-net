//! 3D circular loiter orbit vector-field heading and altitude guidance.

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OrbitDirection {
    Cw,
    Ccw,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LoiterOrbitConfig {
    pub center_x: f64,
    pub center_y: f64,
    pub center_z: f64,
    pub radius: f64,
    pub direction: OrbitDirection,
    pub k_orbit: f64,
    pub k_alt: f64,
    pub max_climb_rate: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LoiterOrbitCommand {
    pub heading_rad: f64,
    pub cross_track_error: f64,
    pub vertical_rate: f64,
    pub radial_distance: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LoiterOrbitError {
    NonFiniteInput,
    InvalidRadius,
    InvalidGain,
}

pub fn validate_config(cfg: &LoiterOrbitConfig) -> Result<(), LoiterOrbitError> {
    if !cfg.center_x.is_finite()
        || !cfg.center_y.is_finite()
        || !cfg.center_z.is_finite()
        || !cfg.radius.is_finite()
        || !cfg.k_orbit.is_finite()
        || !cfg.k_alt.is_finite()
        || !cfg.max_climb_rate.is_finite()
    {
        return Err(LoiterOrbitError::NonFiniteInput);
    }
    if cfg.radius <= 0.0 {
        return Err(LoiterOrbitError::InvalidRadius);
    }
    if cfg.k_orbit <= 0.0 || cfg.k_alt < 0.0 || cfg.max_climb_rate <= 0.0 {
        return Err(LoiterOrbitError::InvalidGain);
    }
    Ok(())
}

fn normalize_angle(angle: f64) -> f64 {
    angle.sin().atan2(angle.cos())
}

pub fn compute_loiter_orbit(
    cfg: &LoiterOrbitConfig,
    x: f64,
    y: f64,
    z: f64,
) -> Result<LoiterOrbitCommand, LoiterOrbitError> {
    validate_config(cfg)?;
    if !x.is_finite() || !y.is_finite() || !z.is_finite() {
        return Err(LoiterOrbitError::NonFiniteInput);
    }
    let dx = x - cfg.center_x;
    let dy = y - cfg.center_y;
    let d = dx.hypot(dy);
    let cross_track_error = d - cfg.radius;
    let phi = if d < 1e-9 { 0.0 } else { dy.atan2(dx) };
    let dir_sign = match cfg.direction {
        OrbitDirection::Ccw => 1.0,
        OrbitDirection::Cw => -1.0,
    };
    let approach = (cfg.k_orbit * cross_track_error / cfg.radius).atan();
    let heading_rad = normalize_angle(phi + dir_sign * (std::f64::consts::FRAC_PI_2 + approach));
    let vertical_rate = (cfg.k_alt * (cfg.center_z - z)).clamp(-cfg.max_climb_rate, cfg.max_climb_rate);
    Ok(LoiterOrbitCommand {
        heading_rad,
        cross_track_error,
        vertical_rate,
        radial_distance: d,
    })
}
