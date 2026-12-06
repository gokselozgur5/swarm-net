//! Deterministic RANSAC ground plane fitting and landing slope safety estimator.
use crate::vec3::Vec3;

/// Errors returned by LiDAR ground plane fitting and landing validation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GroundPlaneError {
    InsufficientPoints,
    NonFinitePoint,
    InvalidConfig(&'static str),
    DegenerateCloud,
}

/// Fitted 3D ground plane `normal . p + d = 0` with upward `+Z` orientation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PlaneModel {
    pub normal: Vec3,
    pub d: f64,
    pub tilt_rad: f64,
    pub tilt_deg: f64,
}

impl PlaneModel {
    /// Returns signed orthogonal distance from `point` to the plane in meters.
    pub fn signed_distance(&self, point: Vec3) -> f64 {
        self.normal.dot(point) + self.d
    }

    /// Returns absolute orthogonal distance from `point` to the plane in meters.
    pub fn abs_distance(&self, point: Vec3) -> f64 {
        self.signed_distance(point).abs()
    }

    /// Evaluates plane elevation `z` at `(x, y)` if the normal is non-horizontal.
    pub fn height_at(&self, x: f64, y: f64) -> Option<f64> {
        (self.normal.z > 1e-9)
            .then(|| -(self.normal.x * x + self.normal.y * y + self.d) / self.normal.z)
    }
}

/// Deterministic RANSAC parameters for 3-point ground plane estimation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RansacConfig {
    pub max_iterations: usize,
    pub inlier_threshold_m: f64,
    pub seed: u64,
    pub min_cross_norm: f64,
}

impl Default for RansacConfig {
    fn default() -> Self {
        Self {
            max_iterations: 64,
            inlier_threshold_m: 0.08,
            seed: 0x9E37_79B9_7F4A_7C15,
            min_cross_norm: 1e-4,
        }
    }
}

impl RansacConfig {
    /// Validates finite positive threshold, non-zero iteration budget, and area guard.
    pub fn validate(&self) -> Result<(), GroundPlaneError> {
        if self.max_iterations == 0 {
            return Err(GroundPlaneError::InvalidConfig(
                "max_iterations must be positive",
            ));
        }
        if !self.inlier_threshold_m.is_finite() || self.inlier_threshold_m <= 0.0 {
            return Err(GroundPlaneError::InvalidConfig(
                "inlier_threshold_m must be positive",
            ));
        }
        if !self.min_cross_norm.is_finite() || self.min_cross_norm <= 0.0 {
            return Err(GroundPlaneError::InvalidConfig(
                "min_cross_norm must be positive",
            ));
        }
        Ok(())
    }
}

/// Safety thresholds for approving a fitted LiDAR ground patch for landing.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LandingSafetyConfig {
    pub max_tilt_deg: f64,
    pub max_roughness_rms_m: f64,
    pub min_inlier_ratio: f64,
    pub min_inliers: usize,
}

impl Default for LandingSafetyConfig {
    fn default() -> Self {
        Self {
            max_tilt_deg: 12.0,
            max_roughness_rms_m: 0.06,
            min_inlier_ratio: 0.60,
            min_inliers: 6,
        }
    }
}

impl LandingSafetyConfig {
    /// Validates finite landing slope, roughness, and inlier support bounds.
    pub fn validate(&self) -> Result<(), GroundPlaneError> {
        if !self.max_tilt_deg.is_finite() || !(0.0..90.0).contains(&self.max_tilt_deg) {
            return Err(GroundPlaneError::InvalidConfig(
                "max_tilt_deg must be in [0, 90)",
            ));
        }
        if !self.max_roughness_rms_m.is_finite() || self.max_roughness_rms_m < 0.0 {
            return Err(GroundPlaneError::InvalidConfig(
                "max_roughness_rms_m must be non-negative",
            ));
        }
        if !self.min_inlier_ratio.is_finite() || !(0.0..=1.0).contains(&self.min_inlier_ratio) {
            return Err(GroundPlaneError::InvalidConfig(
                "min_inlier_ratio must be in [0, 1]",
            ));
        }
        if self.min_inliers < 3 {
            return Err(GroundPlaneError::InvalidConfig(
                "min_inliers must be at least 3",
            ));
        }
        Ok(())
    }
}

/// Best-fit ground plane and inlier statistics from deterministic RANSAC.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GroundPlaneEstimate {
    pub plane: PlaneModel,
    pub inlier_count: usize,
    pub total_points: usize,
    pub inlier_ratio: f64,
    pub roughness_rms_m: f64,
    pub max_inlier_error_m: f64,
    pub centroid: Vec3,
}

/// Primary rejection cause when a candidate landing patch fails safety checks.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LandingRejection {
    InsufficientInliers,
    LowInlierRatio,
    ExcessiveTilt,
    ExcessiveRoughness,
}

/// Complete landing site safety verdict combining RANSAC fit and safety limits.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LandingAssessment {
    pub safe: bool,
    pub estimate: GroundPlaneEstimate,
    pub rejection: Option<LandingRejection>,
}

fn cross(a: Vec3, b: Vec3) -> Vec3 {
    Vec3::new(
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x,
    )
}

/// Fits an upward-oriented plane through three points, returning `None` if collinear.
pub fn fit_plane_from_three_points(
    p0: Vec3,
    p1: Vec3,
    p2: Vec3,
    min_cross_norm: f64,
) -> Option<PlaneModel> {
    let raw = cross(p1.sub(p0), p2.sub(p0));
    let norm = raw.norm();
    if !norm.is_finite() || norm <= min_cross_norm {
        return None;
    }
    let mut normal = raw.scale(1.0 / norm);
    if normal.z < 0.0 {
        normal = normal.scale(-1.0);
    }
    let tilt_rad = normal.z.clamp(-1.0, 1.0).acos();
    Some(PlaneModel {
        normal,
        d: -normal.dot(p0),
        tilt_rad,
        tilt_deg: tilt_rad.to_degrees(),
    })
}

/// Evaluates `(inlier_count, roughness_rms_m, max_inlier_error_m, centroid)` for a plane.
pub fn evaluate_plane_inliers(
    points: &[Vec3],
    plane: &PlaneModel,
    threshold_m: f64,
) -> (usize, f64, f64, Vec3) {
    let (mut count, mut sum_sq, mut max_err, mut sum_p) = (0usize, 0.0f64, 0.0f64, Vec3::default());
    for &p in points {
        let err = plane.abs_distance(p);
        if err <= threshold_m {
            count += 1;
            sum_sq += err * err;
            max_err = max_err.max(err);
            sum_p = sum_p.add(p);
        }
    }
    if count == 0 {
        return (0, 0.0, 0.0, Vec3::default());
    }
    let inv = 1.0 / count as f64;
    (count, (sum_sq * inv).sqrt(), max_err, sum_p.scale(inv))
}

fn splitmix64(mut x: u64) -> u64 {
    x = x.wrapping_add(0x9E37_79B9_7F4A_7C15);
    x = (x ^ (x >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    x ^ (x >> 31)
}

fn sample_triplet(seed: u64, iter: usize, len: usize) -> (usize, usize, usize) {
    let s = seed ^ (iter as u64).wrapping_mul(0xD6E8_FEB8_6659_FD93);
    let i0 = (splitmix64(s) as usize) % len;
    let mut i1 = (splitmix64(s.wrapping_add(1)) as usize) % (len - 1);
    if i1 >= i0 {
        i1 += 1;
    }
    let (lo, hi) = if i0 < i1 { (i0, i1) } else { (i1, i0) };
    let mut i2 = (splitmix64(s.wrapping_add(2)) as usize) % (len - 2);
    if i2 >= lo {
        i2 += 1;
    }
    if i2 >= hi {
        i2 += 1;
    }
    (i0, i1, i2)
}

/// Estimates the dominant ground plane from 3D points using deterministic RANSAC.
pub fn estimate_ground_plane(
    points: &[Vec3],
    cfg: &RansacConfig,
) -> Result<GroundPlaneEstimate, GroundPlaneError> {
    cfg.validate()?;
    if points.len() < 3 {
        return Err(GroundPlaneError::InsufficientPoints);
    }
    if points
        .iter()
        .any(|p| !p.x.is_finite() || !p.y.is_finite() || !p.z.is_finite())
    {
        return Err(GroundPlaneError::NonFinitePoint);
    }
    let mut best: Option<GroundPlaneEstimate> = None;
    for iter in 0..cfg.max_iterations {
        let (i0, i1, i2) = sample_triplet(cfg.seed, iter, points.len());
        let Some(plane) =
            fit_plane_from_three_points(points[i0], points[i1], points[i2], cfg.min_cross_norm)
        else {
            continue;
        };
        let (inlier_count, roughness_rms_m, max_inlier_error_m, centroid) =
            evaluate_plane_inliers(points, &plane, cfg.inlier_threshold_m);
        let better = best.map_or(true, |b| {
            inlier_count > b.inlier_count
                || (inlier_count == b.inlier_count && roughness_rms_m < b.roughness_rms_m)
        });
        if better {
            let inlier_ratio = inlier_count as f64 / points.len() as f64;
            best = Some(GroundPlaneEstimate {
                plane,
                inlier_count,
                total_points: points.len(),
                inlier_ratio,
                roughness_rms_m,
                max_inlier_error_m,
                centroid,
            });
        }
    }
    best.ok_or(GroundPlaneError::DegenerateCloud)
}

/// Evaluates whether a fitted ground plane satisfies landing safety thresholds.
pub fn evaluate_landing_safety(
    estimate: GroundPlaneEstimate,
    safety: &LandingSafetyConfig,
) -> Result<LandingAssessment, GroundPlaneError> {
    safety.validate()?;
    let rejection = if estimate.inlier_count < safety.min_inliers {
        Some(LandingRejection::InsufficientInliers)
    } else if estimate.inlier_ratio < safety.min_inlier_ratio {
        Some(LandingRejection::LowInlierRatio)
    } else if estimate.plane.tilt_deg > safety.max_tilt_deg {
        Some(LandingRejection::ExcessiveTilt)
    } else if estimate.roughness_rms_m > safety.max_roughness_rms_m {
        Some(LandingRejection::ExcessiveRoughness)
    } else {
        None
    };
    Ok(LandingAssessment {
        safe: rejection.is_none(),
        estimate,
        rejection,
    })
}

/// Runs deterministic RANSAC ground fitting and evaluates landing site safety.
pub fn assess_landing_site(
    points: &[Vec3],
    ransac: &RansacConfig,
    safety: &LandingSafetyConfig,
) -> Result<LandingAssessment, GroundPlaneError> {
    safety.validate()?;
    let estimate = estimate_ground_plane(points, ransac)?;
    evaluate_landing_safety(estimate, safety)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn three_point_fit_upward_orientation_and_collinearity_guard() {
        let p0 = Vec3::new(0.0, 0.0, 1.5);
        let p1 = Vec3::new(0.0, 1.0, 1.5);
        let p2 = Vec3::new(1.0, 0.0, 1.5);
        let plane = fit_plane_from_three_points(p0, p1, p2, 1e-6).unwrap();
        assert!((plane.normal.z - 1.0).abs() < 1e-12);
        assert!((plane.d + 1.5).abs() < 1e-12);
        assert!(plane.tilt_deg.abs() < 1e-9);
        assert!((plane.height_at(4.0, -2.0).unwrap() - 1.5).abs() < 1e-12);

        let collinear = fit_plane_from_three_points(
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 1.0, 0.0),
            Vec3::new(2.0, 2.0, 0.0),
            1e-6,
        );
        assert!(collinear.is_none());
    }

    #[test]
    fn tilt_angle_matches_known_ramp_slope() {
        let slope_rad = 30.0_f64.to_radians();
        let p0 = Vec3::new(0.0, 0.0, 0.0);
        let p1 = Vec3::new(1.0, 0.0, slope_rad.tan());
        let p2 = Vec3::new(0.0, 1.0, 0.0);
        let plane = fit_plane_from_three_points(p0, p1, p2, 1e-6).unwrap();
        assert!((plane.tilt_deg - 30.0).abs() < 1e-9);
        assert!((plane.signed_distance(Vec3::new(0.0, 0.0, 1.0)) - plane.normal.z).abs() < 1e-9);
    }

    #[test]
    fn validation_rejects_bad_inputs_and_degenerate_clouds() {
        let cfg = RansacConfig::default();
        assert_eq!(
            estimate_ground_plane(&[Vec3::default(); 2], &cfg),
            Err(GroundPlaneError::InsufficientPoints)
        );
        let nan_pts = [
            Vec3::default(),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, f64::NAN, 0.0),
        ];
        assert_eq!(
            estimate_ground_plane(&nan_pts, &cfg),
            Err(GroundPlaneError::NonFinitePoint)
        );
        let line = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(2.0, 0.0, 0.0),
        ];
        assert_eq!(
            estimate_ground_plane(&line, &cfg),
            Err(GroundPlaneError::DegenerateCloud)
        );
        let bad_cfg = RansacConfig {
            inlier_threshold_m: 0.0,
            ..cfg
        };
        assert!(matches!(
            estimate_ground_plane(&line, &bad_cfg),
            Err(GroundPlaneError::InvalidConfig(_))
        ));
    }

    #[test]
    fn ransac_recovers_plane_with_outliers_and_evaluates_roughness() {
        let mut pts = Vec::new();
        for ix in 0..4 {
            for iy in 0..4 {
                let z = if (ix + iy) % 2 == 0 { 0.02 } else { -0.02 };
                pts.push(Vec3::new(ix as f64, iy as f64, z));
            }
        }
        pts.extend_from_slice(&[Vec3::new(1.0, 1.0, 2.5), Vec3::new(2.0, 2.0, -3.0)]);
        let cfg = RansacConfig {
            max_iterations: 96,
            inlier_threshold_m: 0.05,
            ..RansacConfig::default()
        };
        let est1 = estimate_ground_plane(&pts, &cfg).unwrap();
        let est2 = estimate_ground_plane(&pts, &cfg).unwrap();
        assert_eq!(est1, est2);
        assert_eq!(est1.inlier_count, 16);
        assert!(est1.roughness_rms_m <= 0.041);
        let res = assess_landing_site(&pts, &cfg, &LandingSafetyConfig::default()).unwrap();
        assert!(res.safe && res.rejection.is_none());
    }

    #[test]
    fn landing_safety_rejects_excessive_tilt_roughness_and_low_support() {
        let ransac = RansacConfig::default();
        let safety = LandingSafetyConfig::default();
        let steep = vec![
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.4),
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(1.0, 1.0, 0.4),
            Vec3::new(2.0, 0.0, 0.8),
            Vec3::new(2.0, 1.0, 0.8),
        ];
        assert_eq!(
            assess_landing_site(&steep, &ransac, &safety)
                .unwrap()
                .rejection,
            Some(LandingRejection::ExcessiveTilt)
        );
        let sparse = vec![
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(1.0, 1.0, 0.0),
        ];
        assert_eq!(
            assess_landing_site(&sparse, &ransac, &safety)
                .unwrap()
                .rejection,
            Some(LandingRejection::InsufficientInliers)
        );
        let rough_pts: Vec<Vec3> = (0..8)
            .map(|i| {
                Vec3::new(
                    (i / 2) as f64,
                    (i % 2) as f64,
                    if (i / 2 + i % 2) % 2 == 0 {
                        0.05
                    } else {
                        -0.05
                    },
                )
            })
            .collect();
        let rough_ransac = RansacConfig {
            inlier_threshold_m: 0.12,
            ..ransac
        };
        assert_eq!(
            assess_landing_site(
                &rough_pts,
                &rough_ransac,
                &LandingSafetyConfig {
                    max_roughness_rms_m: 0.03,
                    ..safety
                }
            )
            .unwrap()
            .rejection,
            Some(LandingRejection::ExcessiveRoughness)
        );
    }
}
