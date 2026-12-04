//! 2D LiDAR scan simulation and obstacle detection primitives.

use crate::vec3::Vec3;

/// Configuration for a 2D planar LiDAR sensor.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LidarConfig {
    pub min_range: f32,
    pub max_range: f32,
    pub fov_rad: f32,
    pub num_beams: usize,
}

impl Default for LidarConfig {
    fn default() -> Self {
        Self {
            min_range: 0.2,
            max_range: 30.0,
            fov_rad: std::f32::consts::PI,
            num_beams: 36,
        }
    }
}

/// Result of a 2D LiDAR scan.
#[derive(Debug, Clone, PartialEq)]
pub struct LidarScan {
    pub ranges: Vec<f32>,
    pub angle_min: f32,
    pub angle_increment: f32,
}

fn ray_circle_hit(ox: f32, oy: f32, dx: f32, dy: f32, cx: f32, cy: f32, r: f32) -> Option<f32> {
    let fx = ox - cx;
    let fy = oy - cy;
    let b = 2.0 * (fx * dx + fy * dy);
    let c = fx * fx + fy * fy - r * r;
    let disc = b * b - 4.0 * c;
    if disc < 0.0 {
        return None;
    }
    let t = (-b - disc.sqrt()) * 0.5;
    (t >= 0.0).then_some(t)
}

/// Simulates a 2D planar LiDAR scan against circular obstacles in XY.
pub fn simulate_lidar_scan(
    origin: Vec3,
    heading_rad: f32,
    obstacles: &[Vec3],
    obstacle_radius: f32,
    config: &LidarConfig,
) -> LidarScan {
    let n = config.num_beams.max(1);
    let angle_min = -0.5 * config.fov_rad;
    let inc = if n > 1 { config.fov_rad / (n - 1) as f32 } else { 0.0 };
    let mut ranges = Vec::with_capacity(n);
    for i in 0..n {
        let angle = heading_rad + angle_min + i as f32 * inc;
        let (dy, dx) = angle.sin_cos();
        let mut best = config.max_range;
        for obs in obstacles {
            if let Some(d) = ray_circle_hit(origin.x, origin.y, dx, dy, obs.x, obs.y, obstacle_radius) {
                if d >= config.min_range && d < best {
                    best = d;
                }
            }
        }
        ranges.push(best);
    }
    LidarScan { ranges, angle_min, angle_increment: inc }
}

/// Returns the closest `(distance, relative_angle_rad)` within max_range, if any.
pub fn nearest_obstacle(scan: &LidarScan) -> Option<(f32, f32)> {
    scan.ranges
        .iter()
        .enumerate()
        .min_by(|a, b| a.1.total_cmp(b.1))
        .map(|(i, &d)| (d, scan.angle_min + i as f32 * scan.angle_increment))
}

/// Returns true if all beams within `[-half_cone_rad, +half_cone_rad]` are >= `min_clearance`.
pub fn is_path_clear(scan: &LidarScan, half_cone_rad: f32, min_clearance: f32) -> bool {
    scan.ranges.iter().enumerate().all(|(i, &d)| {
        let angle = scan.angle_min + i as f32 * scan.angle_increment;
        angle.abs() > half_cone_rad || d >= min_clearance
    })
}
