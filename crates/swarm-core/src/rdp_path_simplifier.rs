//! Ramer-Douglas-Peucker 2D/3D waypoint polyline simplifier.

use core::fmt;

/// A 3D waypoint coordinate in meters (use `z = 0.0` for 2D paths).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RdpWaypoint {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl RdpWaypoint {
    /// Creates a new 3D waypoint.
    pub const fn new(x: f64, y: f64, z: f64) -> Self {
        Self { x, y, z }
    }
}

/// Validation errors for RDP path simplification.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RdpError {
    NegativeEpsilon,
    NonFiniteEpsilon,
    NonFiniteWaypoint { index: usize },
}

impl fmt::Display for RdpError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NegativeEpsilon => write!(f, "epsilon must be non-negative"),
            Self::NonFiniteEpsilon => write!(f, "epsilon must be finite"),
            Self::NonFiniteWaypoint { index } => write!(f, "waypoint {index} is non-finite"),
        }
    }
}

impl std::error::Error for RdpError {}

/// Validates epsilon tolerance and finite coordinates for all waypoints.
pub fn validate_rdp_inputs(waypoints: &[RdpWaypoint], epsilon: f64) -> Result<(), RdpError> {
    if !epsilon.is_finite() {
        return Err(RdpError::NonFiniteEpsilon);
    }
    if epsilon < 0.0 {
        return Err(RdpError::NegativeEpsilon);
    }
    for (index, wp) in waypoints.iter().enumerate() {
        if !(wp.x.is_finite() && wp.y.is_finite() && wp.z.is_finite()) {
            return Err(RdpError::NonFiniteWaypoint { index });
        }
    }
    Ok(())
}
