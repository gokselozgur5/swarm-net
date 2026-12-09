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
    pub range_max: f32,
}

fn ray_circle_hit(ox: f32, oy: f32, dx: f32, dy: f32, cx: f32, cy: f32, r: f32) -> Option<f32> {
    let fx = ox - cx;
    let fy = oy - cy;
    let b = 2.0 * (fx * dx + fy * dy);
    let c = fx * fx + fy * fy - r * r;
    if c <= 0.0 {
        return Some(0.0);
    }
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
    let inc = if n > 1 {
        config.fov_rad / (n - 1) as f32
    } else {
        0.0
    };
    let mut ranges = Vec::with_capacity(n);
    for i in 0..n {
        let angle = heading_rad + angle_min + i as f32 * inc;
        let (dy, dx) = angle.sin_cos();
        let mut best = config.max_range;
        for obs in obstacles {
            if let Some(d) = ray_circle_hit(
                origin.x as f32,
                origin.y as f32,
                dx,
                dy,
                obs.x as f32,
                obs.y as f32,
                obstacle_radius,
            ) {
                if d < best {
                    best = d;
                }
            }
        }
        if best < config.min_range {
            best = 0.0;
        }
        ranges.push(best);
    }
    LidarScan {
        ranges,
        angle_min,
        angle_increment: inc,
        range_max: config.max_range,
    }
}

/// Returns the closest `(distance, relative_angle_rad)` within max_range, if any.
pub fn nearest_obstacle(scan: &LidarScan) -> Option<(f32, f32)> {
    scan.ranges
        .iter()
        .enumerate()
        .filter(|&(_, &d)| d < scan.range_max)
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scan_detects_front_obstacle() {
        let cfg = LidarConfig {
            min_range: 0.2,
            max_range: 20.0,
            fov_rad: 1.0,
            num_beams: 5,
        };
        let obs = [Vec3::new(5.0, 0.0, 0.0)];
        let scan = simulate_lidar_scan(Vec3::new(0.0, 0.0, 0.0), 0.0, &obs, 1.0, &cfg);
        assert_eq!(scan.ranges.len(), 5);
        assert!((scan.ranges[2] - 4.0).abs() < 1e-4);
        assert!(!is_path_clear(&scan, 0.1, 5.0));
    }

    #[test]
    fn nearest_obstacle_returns_closest_beam() {
        let cfg = LidarConfig {
            min_range: 0.2,
            max_range: 20.0,
            fov_rad: std::f32::consts::PI,
            num_beams: 9,
        };
        let obs = [Vec3::new(10.0, 0.0, 0.0), Vec3::new(0.0, 3.0, 0.0)];
        let scan = simulate_lidar_scan(Vec3::new(0.0, 0.0, 0.0), 0.0, &obs, 0.5, &cfg);
        let (dist, angle) = nearest_obstacle(&scan).unwrap();
        assert!((dist - 2.5).abs() < 1e-4);
        assert!((angle - std::f32::consts::FRAC_PI_2).abs() < 1e-4);
    }

    #[test]
    fn clear_path_when_no_obstacles() {
        let cfg = LidarConfig::default();
        let scan = simulate_lidar_scan(Vec3::new(0.0, 0.0, 0.0), 0.0, &[], 1.0, &cfg);
        assert!(is_path_clear(&scan, 0.5, 29.0));
    }

    #[test]
    fn nearest_obstacle_returns_none_when_no_beam_hits() {
        let cfg = LidarConfig::default();
        let empty_scan = simulate_lidar_scan(Vec3::new(0.0, 0.0, 0.0), 0.0, &[], 1.0, &cfg);
        assert_eq!(nearest_obstacle(&empty_scan), None);

        let far_obs = [Vec3::new(100.0, 0.0, 0.0)];
        let far_scan = simulate_lidar_scan(Vec3::new(0.0, 0.0, 0.0), 0.0, &far_obs, 1.0, &cfg);
        assert_eq!(nearest_obstacle(&far_scan), None);
    }

    #[test]
    fn close_obstacle_below_min_range_blocks_beam_and_occludes_farther() {
        let cfg = LidarConfig::default();
        let obs = [Vec3::new(1.1, 0.0, 0.0), Vec3::new(6.5, 0.0, 0.0)];
        let scan = simulate_lidar_scan(Vec3::new(0.0, 0.0, 0.0), 0.0, &obs, 1.0, &cfg);
        assert!(!is_path_clear(&scan, 0.5, 2.0));
        let (dist, _) = nearest_obstacle(&scan).expect("blocked beam must report obstacle");
        assert!(dist < cfg.min_range);
    }

    #[test]
    fn sensor_inside_obstacle_blocks_all_beams() {
        let cfg = LidarConfig::default();
        let obs = [Vec3::new(0.5, 0.0, 0.0)];
        let scan = simulate_lidar_scan(Vec3::new(0.0, 0.0, 0.0), 0.0, &obs, 1.0, &cfg);
        assert!(!is_path_clear(&scan, 0.5, 2.0));
        assert!(scan.ranges.iter().all(|&d| d < cfg.min_range));
    }
}
