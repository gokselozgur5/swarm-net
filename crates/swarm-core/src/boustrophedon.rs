//! Boustrophedon (lawnmower) 2D coverage path planner.

use std::fmt;

#[derive(Debug, Clone, PartialEq)]
pub enum BoustroError {
    InvalidDimensions,
    InvalidSwath,
}

impl fmt::Display for BoustroError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidDimensions => write!(f, "width and height must be positive"),
            Self::InvalidSwath => write!(f, "swath width must be positive"),
        }
    }
}

impl std::error::Error for BoustroError {}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Waypoint2D {
    pub x: f64,
    pub y: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BoustroConfig {
    pub origin: Waypoint2D,
    pub width: f64,
    pub height: f64,
    pub swath_width: f64,
    pub angle_rad: f64,
    pub overshoot: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct BoustroPath {
    pub waypoints: Vec<Waypoint2D>,
    pub lane_count: usize,
    pub total_length: f64,
}
