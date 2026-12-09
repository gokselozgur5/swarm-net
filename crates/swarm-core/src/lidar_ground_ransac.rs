/// Fitted 3D ground plane `nx*x + ny*y + nz*z + d = 0` with unit normal.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GroundPlane {
    pub normal: [f64; 3],
    pub d: f64,
}

/// Configuration for deterministic 3D LiDAR ground-plane RANSAC.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RansacConfig {
    pub distance_threshold: f64,
    pub min_up_cos: f64,
}

/// Partition of input point indices into ground inliers and obstacles.
#[derive(Debug, Clone, PartialEq)]
pub struct RansacResult {
    pub plane: GroundPlane,
    pub inlier_indices: Vec<usize>,
    pub obstacle_indices: Vec<usize>,
}

/// Errors returned by deterministic ground-plane fitting.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RansacError {
    InsufficientPoints,
    NonFinitePoint,
    InvalidConfig,
    NoValidPlane,
}

pub(crate) fn validate_inputs(points: &[[f64; 3]], cfg: RansacConfig) -> Result<(), RansacError> {
    if !cfg.distance_threshold.is_finite()
        || cfg.distance_threshold <= 0.0
        || !cfg.min_up_cos.is_finite()
        || !(0.0..=1.0).contains(&cfg.min_up_cos)
    {
        return Err(RansacError::InvalidConfig);
    }
    if points.len() < 3 {
        return Err(RansacError::InsufficientPoints);
    }
    if points
        .iter()
        .any(|p| !p[0].is_finite() || !p[1].is_finite() || !p[2].is_finite())
    {
        return Err(RansacError::NonFinitePoint);
    }
    Ok(())
}

/// Fits a unit-normal plane through three points, orienting normal upward (+Z).
pub fn fit_plane_triplet(a: [f64; 3], b: [f64; 3], c: [f64; 3]) -> Option<GroundPlane> {
    let ab = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let ac = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
    let mut n = [
        ab[1] * ac[2] - ab[2] * ac[1],
        ab[2] * ac[0] - ab[0] * ac[2],
        ab[0] * ac[1] - ab[1] * ac[0],
    ];
    let norm = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
    if norm <= 1e-12 {
        return None;
    }
    let sign = if n[2] < 0.0 { -1.0 } else { 1.0 };
    n = [sign * n[0] / norm, sign * n[1] / norm, sign * n[2] / norm];
    let d = -(n[0] * a[0] + n[1] * a[1] + n[2] * a[2]);
    Some(GroundPlane { normal: n, d })
}

/// Deterministic RANSAC ground-plane fitter and inlier/obstacle classifier.
pub fn fit_ground_ransac(
    points: &[[f64; 3]],
    cfg: RansacConfig,
) -> Result<RansacResult, RansacError> {
    validate_inputs(points, cfg)?;
    let mut best: Option<(usize, GroundPlane)> = None;
    for i in 0..points.len() {
        for j in (i + 1)..points.len() {
            for k in (j + 1)..points.len() {
                let Some(plane) = fit_plane_triplet(points[i], points[j], points[k]) else {
                    continue;
                };
                if plane.normal[2] < cfg.min_up_cos {
                    continue;
                }
                let count = points
                    .iter()
                    .filter(|p| {
                        (plane.normal[0] * p[0]
                            + plane.normal[1] * p[1]
                            + plane.normal[2] * p[2]
                            + plane.d)
                            .abs()
                            <= cfg.distance_threshold
                    })
                    .count();
                let is_better = match best {
                    None => true,
                    Some((b_cnt, _)) => count > b_cnt,
                };
                if is_better {
                    best = Some((count, plane));
                }
            }
        }
    }
    let (_, plane) = best.ok_or(RansacError::NoValidPlane)?;
    let (mut inlier_indices, mut obstacle_indices) = (Vec::new(), Vec::new());
    for (idx, p) in points.iter().enumerate() {
        let dist =
            (plane.normal[0] * p[0] + plane.normal[1] * p[1] + plane.normal[2] * p[2] + plane.d)
                .abs();
        if dist <= cfg.distance_threshold {
            inlier_indices.push(idx);
        } else {
            obstacle_indices.push(idx);
        }
    }
    Ok(RansacResult {
        plane,
        inlier_indices,
        obstacle_indices,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_insufficient_and_non_finite_points() {
        let cfg = RansacConfig {
            distance_threshold: 0.1,
            min_up_cos: 0.8,
        };
        assert_eq!(
            fit_ground_ransac(&[[0.0, 0.0, 0.0]], cfg),
            Err(RansacError::InsufficientPoints)
        );
        let nan_pts = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, f64::NAN, 0.0]];
        assert_eq!(
            fit_ground_ransac(&nan_pts, cfg),
            Err(RansacError::NonFinitePoint)
        );
        let inf_pts = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, f64::INFINITY, 0.0]];
        assert_eq!(
            fit_ground_ransac(&inf_pts, cfg),
            Err(RansacError::NonFinitePoint)
        );
    }

    #[test]
    fn rejects_collinear_points() {
        let cfg = RansacConfig {
            distance_threshold: 0.1,
            min_up_cos: 0.8,
        };
        let pts = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]];
        assert_eq!(fit_ground_ransac(&pts, cfg), Err(RansacError::NoValidPlane));
    }

    #[test]
    fn partitions_ground_and_obstacles_deterministically() {
        let cfg = RansacConfig {
            distance_threshold: 0.15,
            min_up_cos: 0.9,
        };
        let pts = [
            [0.0, 0.0, 0.0],
            [2.0, 0.0, 0.02],
            [0.0, 2.0, -0.02],
            [2.0, 2.0, 0.01],
            [1.0, 1.0, 2.5],
        ];
        let res = fit_ground_ransac(&pts, cfg).unwrap();
        assert!(res.plane.normal[2] > 0.95);
        assert_eq!(res.inlier_indices, vec![0, 1, 2, 3]);
        assert_eq!(res.obstacle_indices, vec![4]);
    }
}
