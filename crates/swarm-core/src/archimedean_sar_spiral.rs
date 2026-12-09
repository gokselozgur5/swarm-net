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

/// Generates expanding Archimedean spiral waypoints with constant arc-step sampling.
pub fn generate_spiral_waypoints(config: &SpiralConfig) -> Result<Vec<SpiralWaypoint>, SpiralError> {
    config.validate()?;
    let b = config.growth_rate();
    let mut theta = 0.0_f64;
    let mut waypoints = Vec::new();

    loop {
        let r = b * theta;
        if r > config.max_radius_m {
            break;
        }
        let angle = config.initial_angle_rad + theta;
        waypoints.push(SpiralWaypoint {
            x: config.center_x + r * angle.cos(),
            y: config.center_y + r * angle.sin(),
            radius_m: r,
            angle_rad: angle,
        });
        let ds_dtheta = (r * r + b * b).sqrt();
        theta += config.arc_step_m / ds_dtheta;
    }

    Ok(waypoints)
}

/// Computes total Euclidean path length across a sequence of waypoints.
pub fn total_path_length(waypoints: &[SpiralWaypoint]) -> f64 {
    waypoints
        .windows(2)
        .map(|w| (w[1].x - w[0].x).hypot(w[1].y - w[0].y))
        .sum()
}
