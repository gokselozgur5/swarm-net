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
