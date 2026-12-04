//! 2D Iterative Closest Point (ICP) scan matching.

/// 2D point for scan matching.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Point2D {
    pub x: f64,
    pub y: f64,
}

/// 2D rigid transform (rotation + translation).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Transform2D {
    pub theta_rad: f64,
    pub tx: f64,
    pub ty: f64,
}

/// Configuration for 2D ICP alignment.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct IcpConfig {
    pub max_iterations: usize,
    pub convergence_tol: f64,
    pub max_correspondence_dist: f64,
}

impl Default for IcpConfig {
    fn default() -> Self {
        Self {
            max_iterations: 50,
            convergence_tol: 1e-6,
            max_correspondence_dist: 1.0,
        }
    }
}

/// Result of 2D ICP scan matching.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct IcpResult {
    pub transform: Transform2D,
    pub mean_squared_error: f64,
    pub iterations: usize,
    pub converged: bool,
}

/// Errors returned by 2D ICP.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum IcpError {
    EmptyScan,
    NoCorrespondences,
}
