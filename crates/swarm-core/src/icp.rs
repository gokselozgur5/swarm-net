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
    if max_dist < 0.0 || max_dist.is_nan() {
        return Vec::new();
    }
    let max_d2 = max_dist * max_dist;
    let mut pairs = Vec::with_capacity(source.len());
    for &sp in source {
        let mut best_d2 = max_d2;
        let mut best_tp = None;
        for &tp in target {
            let dx = sp.x - tp.x;
            let dy = sp.y - tp.y;
            let d2 = dx * dx + dy * dy;
            let keep = match best_tp {
                None => d2 <= best_d2,
                Some(_) => d2 < best_d2,
            };
            if keep {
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

/// Solve 2D rigid transform aligning `pairs` (source -> target) via 2x2 SVD/Procrustes.
pub fn solve_rigid_2d(pairs: &[(Point2D, Point2D)]) -> Result<Transform2D, IcpError> {
    if pairs.is_empty() {
        return Err(IcpError::NoCorrespondences);
    }
    let n = pairs.len() as f64;
    let (mut sx, mut sy, mut tx_sum, mut ty_sum) = (0.0, 0.0, 0.0, 0.0);
    for &(s, t) in pairs {
        sx += s.x;
        sy += s.y;
        tx_sum += t.x;
        ty_sum += t.y;
    }
    let (msx, msy) = (sx / n, sy / n);
    let (mtx, mty) = (tx_sum / n, ty_sum / n);

    let (mut s_xx, mut s_xy, mut s_yx, mut s_yy) = (0.0, 0.0, 0.0, 0.0);
    for &(s, t) in pairs {
        let (dx_s, dy_s) = (s.x - msx, s.y - msy);
        let (dx_t, dy_t) = (t.x - mtx, t.y - mty);
        s_xx += dx_s * dx_t;
        s_xy += dx_s * dy_t;
        s_yx += dy_s * dx_t;
        s_yy += dy_s * dy_t;
    }

    let theta_rad = (s_xy - s_yx).atan2(s_xx + s_yy);
    let (sin_t, cos_t) = theta_rad.sin_cos();
    let tx = mtx - (cos_t * msx - sin_t * msy);
    let ty = mty - (sin_t * msx + cos_t * msy);
    Ok(Transform2D { theta_rad, tx, ty })
}

fn compose_transform(a: Transform2D, b: Transform2D) -> Transform2D {
    let (s, c) = a.theta_rad.sin_cos();
    Transform2D {
        theta_rad: a.theta_rad + b.theta_rad,
        tx: c * b.tx - s * b.ty + a.tx,
        ty: s * b.tx + c * b.ty + a.ty,
    }
}

/// Align `source` scan onto `target` scan using iterative closest point.
pub fn icp_align_2d(
    source: &[Point2D],
    target: &[Point2D],
    config: IcpConfig,
) -> Result<IcpResult, IcpError> {
    if source.is_empty() || target.is_empty() {
        return Err(IcpError::EmptyScan);
    }
    let mut total = Transform2D {
        theta_rad: 0.0,
        tx: 0.0,
        ty: 0.0,
    };
    let mut prev_mse = f64::INFINITY;
    let mut converged = false;
    let mut iterations = 0;

    for iter in 0..config.max_iterations {
        iterations = iter + 1;
        let transformed: Vec<Point2D> = source.iter().map(|&p| transform_point(p, total)).collect();
        let pairs = find_correspondences(&transformed, target, config.max_correspondence_dist);
        let step = solve_rigid_2d(&pairs)?;
        total = compose_transform(step, total);

        let mse = pairs
            .iter()
            .map(|&(s, t)| {
                let p = transform_point(s, step);
                (p.x - t.x).powi(2) + (p.y - t.y).powi(2)
            })
            .sum::<f64>()
            / pairs.len() as f64;
        if (prev_mse - mse).abs() < config.convergence_tol {
            prev_mse = mse;
            converged = true;
            break;
        }
        prev_mse = mse;
    }

    Ok(IcpResult {
        transform: total,
        mean_squared_error: prev_mse,
        iterations,
        converged,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn icp_aligns_known_rigid_transform() {
        let target = vec![
            Point2D { x: 0.0, y: 0.0 },
            Point2D { x: 1.0, y: 0.0 },
            Point2D { x: 1.0, y: 1.0 },
            Point2D { x: 0.0, y: 1.0 },
        ];
        let gt = Transform2D {
            theta_rad: 0.15,
            tx: 0.3,
            ty: -0.2,
        };
        let inv = Transform2D {
            theta_rad: -gt.theta_rad,
            tx: -(gt.theta_rad.cos() * gt.tx + gt.theta_rad.sin() * gt.ty),
            ty: -(-gt.theta_rad.sin() * gt.tx + gt.theta_rad.cos() * gt.ty),
        };
        let source: Vec<Point2D> = target.iter().map(|&p| transform_point(p, inv)).collect();
        let res = icp_align_2d(&source, &target, IcpConfig::default()).unwrap();
        assert!(res.converged);
        assert!(res.mean_squared_error < 1e-8);
        assert!((res.transform.theta_rad - gt.theta_rad).abs() < 1e-4);
    }

    #[test]
    fn icp_rejects_empty_scan() {
        let p = vec![Point2D { x: 0.0, y: 0.0 }];
        assert_eq!(
            icp_align_2d(&[], &p, IcpConfig::default()),
            Err(IcpError::EmptyScan)
        );
        assert_eq!(
            icp_align_2d(&p, &[], IcpConfig::default()),
            Err(IcpError::EmptyScan)
        );
    }

    #[test]
    fn find_correspondences_rejects_negative_max_dist() {
        let p = vec![Point2D { x: 0.0, y: 0.0 }];
        assert!(find_correspondences(&p, &p, -1.0).is_empty());
    }

    #[test]
    fn find_correspondences_keeps_first_on_equal_distance() {
        let source = vec![Point2D { x: 0.0, y: 0.0 }];
        let target = vec![Point2D { x: 1.0, y: 0.0 }, Point2D { x: -1.0, y: 0.0 }];
        let pairs = find_correspondences(&source, &target, 1.0);
        assert_eq!(pairs.len(), 1);
        assert_eq!(pairs[0].1.x, 1.0);
        assert_eq!(pairs[0].1.y, 0.0);
    }
}
