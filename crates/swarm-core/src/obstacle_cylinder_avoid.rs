//! 3D cylindrical obstacle tangent bypass velocity generator.

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CylinderObstacle {
    pub cx: f64,
    pub cy: f64,
    pub radius: f64,
    pub min_z: f64,
    pub max_z: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AvoidConfig {
    pub safety_margin: f64,
    pub max_speed: f64,
    pub tangent_gain: f64,
    pub radial_gain: f64,
}

impl Default for AvoidConfig {
    fn default() -> Self {
        Self {
            safety_margin: 5.0,
            max_speed: 15.0,
            tangent_gain: 1.0,
            radial_gain: 1.5,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum AvoidError {
    InvalidInput(&'static str),
}

pub fn validate_inputs(
    pos: [f64; 3],
    vel: [f64; 3],
    obs: &CylinderObstacle,
    cfg: &AvoidConfig,
) -> Result<(), AvoidError> {
    if pos.iter().chain(vel.iter()).any(|v| !v.is_finite()) {
        return Err(AvoidError::InvalidInput("non-finite position or velocity"));
    }
    if !obs.cx.is_finite() || !obs.cy.is_finite() || !obs.radius.is_finite()
        || !obs.min_z.is_finite() || !obs.max_z.is_finite()
    {
        return Err(AvoidError::InvalidInput("non-finite obstacle parameter"));
    }
    if obs.radius <= 0.0 || obs.min_z > obs.max_z {
        return Err(AvoidError::InvalidInput("invalid cylinder geometry"));
    }
    if !cfg.safety_margin.is_finite() || cfg.safety_margin < 0.0
        || !cfg.max_speed.is_finite() || cfg.max_speed <= 0.0
        || !cfg.tangent_gain.is_finite() || !cfg.radial_gain.is_finite()
    {
        return Err(AvoidError::InvalidInput("invalid avoid config"));
    }
    Ok(())
}
