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
