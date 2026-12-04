//! Lightweight 2D SLAM pose and occupancy grid primitives.

/// 2D robot pose in world coordinates (meters, radians).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Pose2D {
    pub x: f64,
    pub y: f64,
    pub theta: f64,
}

impl Pose2D {
    /// Creates a new 2D pose.
    pub fn new(x: f64, y: f64, theta: f64) -> Self {
        Self { x, y, theta }
    }

    /// Applies an odometry delta in the local frame.
    pub fn apply_odom(&mut self, dx: f64, dy: f64, dtheta: f64) {
        let (sin_t, cos_t) = self.theta.sin_cos();
        self.x += dx * cos_t - dy * sin_t;
        self.y += dx * sin_t + dy * cos_t;
        self.theta += dtheta;
    }
}

/// 2D occupancy grid storing log-odds or binary occupancy.
#[derive(Debug, Clone)]
pub struct OccupancyGrid2D {
    pub width: usize,
    pub height: usize,
    pub resolution: f64,
    cells: Vec<i8>,
}

impl OccupancyGrid2D {
    /// Creates an empty grid initialized to unknown (-1).
    pub fn new(width: usize, height: usize, resolution: f64) -> Self {
        Self {
            width,
            height,
            resolution,
            cells: vec![-1; width * height],
        }
    }
}
