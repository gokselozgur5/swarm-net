//! 3D vertical-cylinder flight-volume geofence with altitude bounds and radial clamp.

use std::fmt;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CylinderGeofenceError {
    NonFiniteInput,
    NonPositiveRadius,
    InvertedAltitudeBounds,
    InvalidBrakeMargin,
}

impl fmt::Display for CylinderGeofenceError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NonFiniteInput => write!(f, "all geofence parameters must be finite"),
            Self::NonPositiveRadius => write!(f, "radius must be strictly positive"),
            Self::InvertedAltitudeBounds => write!(f, "min_alt must be strictly less than max_alt"),
            Self::InvalidBrakeMargin => write!(f, "brake_margin must be >= 0 and < radius"),
        }
    }
}

impl std::error::Error for CylinderGeofenceError {}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GeofenceStatus {
    Inside,
    Warning,
    Breached,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CylinderGeofenceConfig {
    pub center_x: f64,
    pub center_y: f64,
    pub radius: f64,
    pub min_alt: f64,
    pub max_alt: f64,
    pub brake_margin: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CylinderGeofence {
    pub config: CylinderGeofenceConfig,
}

impl CylinderGeofence {
    pub fn new(config: CylinderGeofenceConfig) -> Result<Self, CylinderGeofenceError> {
        let vals = [
            config.center_x,
            config.center_y,
            config.radius,
            config.min_alt,
            config.max_alt,
            config.brake_margin,
        ];
        if vals.iter().any(|v| !v.is_finite()) {
            return Err(CylinderGeofenceError::NonFiniteInput);
        }
        if config.radius <= 0.0 {
            return Err(CylinderGeofenceError::NonPositiveRadius);
        }
        if config.min_alt >= config.max_alt {
            return Err(CylinderGeofenceError::InvertedAltitudeBounds);
        }
        if config.brake_margin < 0.0 || config.brake_margin >= config.radius {
            return Err(CylinderGeofenceError::InvalidBrakeMargin);
        }
        Ok(Self { config })
    }
}
