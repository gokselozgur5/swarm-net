//! Axial/cube hexagonal grid converter and multi-UAV circular sensor coverage planner.

/// Axial hexagonal grid coordinate `(q, r)`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct HexCoord {
    pub q: i32,
    pub r: i32,
}

/// Errors returned by hexagonal grid configuration and coverage planning.
#[derive(Debug, Clone, PartialEq)]
pub enum HexGridError {
    InvalidHexRadius,
    InvalidSensor,
}

/// Configuration for a pointy-top hexagonal grid.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HexGridConfig {
    pub hex_radius_m: f64,
}

impl HexGridConfig {
    /// Create a validated hexagonal grid configuration.
    pub fn new(hex_radius_m: f64) -> Result<Self, HexGridError> {
        if !hex_radius_m.is_finite() || hex_radius_m <= 0.0 {
            return Err(HexGridError::InvalidHexRadius);
        }
        Ok(Self { hex_radius_m })
    }
}

/// UAV position and circular sensor footprint in meters.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct UavSensor {
    pub id: usize,
    pub x_m: f64,
    pub y_m: f64,
    pub sensor_radius_m: f64,
}
