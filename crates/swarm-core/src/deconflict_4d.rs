//! 4D (x, y, z, t) spatial-temporal trajectory deconfliction.

use crate::vec3::Vec3;

/// A 4D waypoint with 3D position and timestamp in seconds.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Waypoint4D {
    pub pos: Vec3,
    pub time_s: f64,
}

/// A named 4D trajectory consisting of time-ordered waypoints.
#[derive(Debug, Clone, PartialEq)]
pub struct Trajectory4D {
    pub id: String,
    pub waypoints: Vec<Waypoint4D>,
}

/// Detected spatial-temporal conflict between two trajectories.
#[derive(Debug, Clone, PartialEq)]
pub struct Conflict4D {
    pub traj_a: String,
    pub traj_b: String,
    pub time_s: f64,
    pub distance_m: f64,
}

/// Configuration for 4D deconfliction checks and resolution.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DeconflictConfig {
    pub min_separation_m: f64,
    pub sample_dt_s: f64,
    pub shift_step_s: f64,
    pub max_shifts: usize,
}

/// Errors returned by 4D deconfliction operations.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DeconflictError {
    InvalidConfig(&'static str),
    EmptyTrajectory(String),
    UnsortedTimestamps(String),
    UnresolvableConflict(String, String),
}
