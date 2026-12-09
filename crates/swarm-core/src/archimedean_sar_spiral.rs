//! Expanding constant-spacing Archimedean spiral SAR waypoint generator.

use std::f64::consts::TAU;

/// Configuration for an expanding Archimedean spiral search pattern.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SpiralConfig {
    pub center_x: f64,
    pub center_y: f64,
    pub lane_spacing_m: f64,
    pub max_radius_m: f64,
    pub arc_step_m: f64,
    pub initial_angle_rad: f64,
}

/// A single generated search-and-rescue waypoint.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SpiralWaypoint {
    pub x: f64,
    pub y: f64,
    pub radius_m: f64,
    pub angle_rad: f64,
}

/// Validation errors for spiral configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SpiralError {
    NonFiniteParameter,
    NonPositiveSpacing,
    NonPositiveMaxRadius,
    NonPositiveArcStep,
}

impl SpiralConfig {
    /// Validates all configuration parameters.
    pub fn validate(&self) -> Result<(), SpiralError> {
        let vals = [
            self.center_x,
            self.center_y,
            self.lane_spacing_m,
            self.max_radius_m,
            self.arc_step_m,
            self.initial_angle_rad,
        ];
        if vals.iter().any(|v| !v.is_finite()) {
            return Err(SpiralError::NonFiniteParameter);
        }
        if self.lane_spacing_m <= 0.0 {
            return Err(SpiralError::NonPositiveSpacing);
        }
        if self.max_radius_m <= 0.0 {
            return Err(SpiralError::NonPositiveMaxRadius);
        }
        if self.arc_step_m <= 0.0 {
            return Err(SpiralError::NonPositiveArcStep);
        }
        Ok(())
    }

    pub(crate) fn growth_rate(&self) -> f64 {
        self.lane_spacing_m / TAU
    }
}
