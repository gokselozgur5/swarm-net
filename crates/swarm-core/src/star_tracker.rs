//! Lost-in-space star triangle matcher and Wahba attitude estimator.

use crate::vec3::Vec3;
use std::f64::consts::PI;

/// Errors returned by star catalog construction and lost-in-space matching.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StarTrackerError {
    NonFiniteInput,
    DegenerateVector,
    EmptyCatalog,
    InsufficientStars,
    DuplicateCatalogId,
    DegenerateTriangle,
    InvalidConfig(&'static str),
    NoMatchFound,
}

/// Inertial-frame catalog star entry.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CatalogStar {
    pub id: u32,
    pub dir_inertial: Vec3,
    pub magnitude: f64,
}

/// Body-frame observed star centroid direction.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StarObservation {
    pub dir_body: Vec3,
    pub weight: f64,
}

/// Tuning parameters for lost-in-space triangle matching and verification.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StarTrackerConfig {
    pub angle_tol_rad: f64,
    pub min_separation_rad: f64,
    pub max_fov_rad: f64,
    pub residual_tol_rad: f64,
    pub min_matched_stars: usize,
}
