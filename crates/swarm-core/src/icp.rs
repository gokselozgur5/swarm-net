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

/// Apply a 2D rigid transform to a point.
pub fn transform_point(p: Point2D, t: Transform2D) -> Point2D {
    let (s, c) = t.theta_rad.sin_cos();
    Point2D {
        x: c * p.x - s * p.y + t.tx,
        y: s * p.x + c * p.y + t.ty,
    }
}

/// Find nearest-neighbor correspondences within `max_dist`.
pub fn find_correspondences(
    source: &[Point2D],
    target: &[Point2D],
    max_dist: f64,
) -> Vec<(Point2D, Point2D)> {
    let max_d2 = max_dist * max_dist;
    let mut pairs = Vec::with_capacity(source.len());
    for &sp in source {
        let mut best_d2 = max_d2;
        let mut best_tp = None;
        for &tp in target {
            let dx = sp.x - tp.x;
            let dy = sp.y - tp.y;
            let d2 = dx * dx + dy * dy;
            if d2 <= best_d2 {
                best_d2 = d2;
                best_tp = Some(tp);
            }
        }
        if let Some(tp) = best_tp {
            pairs.push((sp, tp));
        }
    }
    pairs
}
