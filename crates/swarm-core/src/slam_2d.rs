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

impl OccupancyGrid2D {
    /// Converts world coordinates (meters) to grid indices if in bounds.
    pub fn world_to_cell(&self, x: f64, y: f64) -> Option<(usize, usize)> {
        if !x.is_finite()
            || !y.is_finite()
            || !self.resolution.is_finite()
            || x < 0.0
            || y < 0.0
            || self.resolution <= 0.0
        {
            return None;
        }
        let gx = (x / self.resolution).floor() as usize;
        let gy = (y / self.resolution).floor() as usize;
        (gx < self.width && gy < self.height).then_some((gx, gy))
    }

    /// Sets occupancy value (0 = free, 100 = occupied) at grid coordinates.
    pub fn set_cell(&mut self, gx: usize, gy: usize, value: i8) {
        if gx < self.width && gy < self.height {
            self.cells[gy * self.width + gx] = value;
        }
    }

    /// Returns occupancy value at grid coordinates, or None if out of bounds.
    pub fn cell(&self, gx: usize, gy: usize) -> Option<i8> {
        (gx < self.width && gy < self.height).then(|| self.cells[gy * self.width + gx])
    }

    /// Marks scan endpoints (range, angle_rad) from the given pose as occupied.
    pub fn update_scan(&mut self, pose: &Pose2D, ranges: &[(f64, f64)]) {
        if !pose.x.is_finite() || !pose.y.is_finite() || !pose.theta.is_finite() {
            return;
        }
        for &(range, angle) in ranges {
            if !range.is_finite() || range <= 0.0 || !angle.is_finite() {
                continue;
            }
            let wx = pose.x + range * (pose.theta + angle).cos();
            let wy = pose.y + range * (pose.theta + angle).sin();
            if let Some((gx, gy)) = self.world_to_cell(wx, wy) {
                self.set_cell(gx, gy, 100);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::FRAC_PI_2;

    #[test]
    fn pose_odometry_rotates_and_translates() {
        let mut pose = Pose2D::new(1.0, 2.0, FRAC_PI_2);
        pose.apply_odom(1.0, 0.0, 0.0);
        assert!((pose.x - 1.0).abs() < 1e-9);
        assert!((pose.y - 3.0).abs() < 1e-9);
    }

    #[test]
    fn grid_scan_marks_occupied_cell() {
        let mut grid = OccupancyGrid2D::new(10, 10, 0.5);
        let pose = Pose2D::new(1.0, 1.0, 0.0);
        grid.update_scan(&pose, &[(1.0, 0.0), (1.0, FRAC_PI_2)]);
        assert_eq!(grid.cell(4, 2), Some(100));
        assert_eq!(grid.cell(2, 4), Some(100));
        assert_eq!(grid.cell(0, 0), Some(-1));
    }

    #[test]
    fn grid_rejects_non_finite_coords_pose_and_ranges() {
        let mut grid = OccupancyGrid2D::new(10, 10, 0.5);
        assert_eq!(grid.world_to_cell(f64::NAN, f64::NAN), None);
        assert_eq!(grid.world_to_cell(f64::NAN, 2.0), None);
        assert_eq!(grid.world_to_cell(f64::INFINITY, 2.0), None);

        let nan_res = OccupancyGrid2D::new(10, 10, f64::NAN);
        assert_eq!(nan_res.world_to_cell(1.0, 1.0), None);

        grid.update_scan(&Pose2D::new(3.0, 3.0, 0.0), &[(f64::NAN, 0.3)]);
        grid.update_scan(&Pose2D::new(3.0, 3.0, f64::NAN), &[(1.0, 0.0)]);
        grid.update_scan(&Pose2D::new(f64::NAN, 3.0, 0.0), &[(1.0, 0.0)]);
        assert_eq!(grid.cell(0, 0), Some(-1));
        assert_eq!(grid.cell(0, 6), Some(-1));
    }
}
