//! 3D multilateration acoustic ranging position solver.

/// 3D anchor position and measured acoustic range.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AnchorMeasurement3d {
    pub position: [f64; 3],
    pub range: f64,
}

/// Configuration for the 3D Gauss-Newton solver.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RangingConfig3d {
    pub max_iterations: usize,
    pub convergence_tol: f64,
    pub damping: f64,
}

impl Default for RangingConfig3d {
    fn default() -> Self {
        Self {
            max_iterations: 32,
            convergence_tol: 1e-6,
            damping: 1e-6,
        }
    }
}

/// Validates anchor measurements for finiteness, non-negative ranges, and count.
pub fn validate_measurements(anchors: &[AnchorMeasurement3d]) -> Result<(), &'static str> {
    if anchors.len() < 4 {
        return Err("at least 4 anchors are required for 3D ranging");
    }
    for anchor in anchors {
        if anchor.position.iter().any(|v| !v.is_finite()) {
            return Err("anchor position must be finite");
        }
        if !anchor.range.is_finite() || anchor.range < 0.0 {
            return Err("anchor range must be finite and non-negative");
        }
    }
    Ok(())
}

/// Solves a 3x3 symmetric positive-definite system via Gaussian elimination.
fn solve_3x3(mut a: [[f64; 3]; 3], mut b: [f64; 3]) -> Option<[f64; 3]> {
    for i in 0..3 {
        let mut pivot = i;
        for r in (i + 1)..3 {
            if a[r][i].abs() > a[pivot][i].abs() {
                pivot = r;
            }
        }
        a.swap(i, pivot);
        b.swap(i, pivot);
        if a[i][i].abs() < 1e-12 {
            return None;
        }
        for r in (i + 1)..3 {
            let f = a[r][i] / a[i][i];
            for c in i..3 {
                a[r][c] -= f * a[i][c];
            }
            b[r] -= f * b[i];
        }
    }
    let mut x = [0.0; 3];
    for i in (0..3).rev() {
        let sum: f64 = ((i + 1)..3).map(|c| a[i][c] * x[c]).sum();
        x[i] = (b[i] - sum) / a[i][i];
    }
    Some(x)
}

/// Estimates 3D target position using damped Gauss-Newton multilateration.
pub fn solve_position_3d(
    anchors: &[AnchorMeasurement3d],
    initial: [f64; 3],
    config: RangingConfig3d,
) -> Result<[f64; 3], &'static str> {
    validate_measurements(anchors)?;
    if initial.iter().any(|v| !v.is_finite()) {
        return Err("initial guess must be finite");
    }
    let mut pos = initial;
    for _ in 0..config.max_iterations {
        let mut h = [
            [config.damping, 0.0, 0.0],
            [0.0, config.damping, 0.0],
            [0.0, 0.0, config.damping],
        ];
        let mut g = [0.0; 3];
        for anchor in anchors {
            let d = [
                pos[0] - anchor.position[0],
                pos[1] - anchor.position[1],
                pos[2] - anchor.position[2],
            ];
            let dist = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt().max(1e-9);
            let res = dist - anchor.range;
            let j = [d[0] / dist, d[1] / dist, d[2] / dist];
            for r in 0..3 {
                g[r] -= j[r] * res;
                for c in 0..3 {
                    h[r][c] += j[r] * j[c];
                }
            }
        }
        let step = solve_3x3(h, g).ok_or("singular Jacobian matrix")?;
        for i in 0..3 {
            pos[i] += step[i];
        }
        if step[0] * step[0] + step[1] * step[1] + step[2] * step[2]
            < config.convergence_tol * config.convergence_tol
        {
            break;
        }
    }
    Ok(pos)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_anchors(target: [f64; 3]) -> Vec<AnchorMeasurement3d> {
        let positions = [
            [0.0, 0.0, 0.0],
            [10.0, 0.0, 0.0],
            [0.0, 10.0, 0.0],
            [0.0, 0.0, 10.0],
        ];
        positions
            .into_iter()
            .map(|p| {
                let d = ((p[0] - target[0]).powi(2)
                    + (p[1] - target[1]).powi(2)
                    + (p[2] - target[2]).powi(2))
                .sqrt();
                AnchorMeasurement3d {
                    position: p,
                    range: d,
                }
            })
            .collect()
    }

    #[test]
    fn test_solve_position_3d_converges() {
        let target = [3.0, 4.0, 5.0];
        let anchors = sample_anchors(target);
        let est = solve_position_3d(&anchors, [1.0, 1.0, 1.0], RangingConfig3d::default()).unwrap();
        for i in 0..3 {
            assert!((est[i] - target[i]).abs() < 1e-4);
        }
    }

    #[test]
    fn test_insufficient_anchors_rejected() {
        let anchors = &sample_anchors([1.0, 1.0, 1.0])[..3];
        assert!(solve_position_3d(anchors, [0.0, 0.0, 0.0], RangingConfig3d::default()).is_err());
    }

    #[test]
    fn test_non_finite_input_rejected() {
        let mut anchors = sample_anchors([1.0, 1.0, 1.0]);
        anchors[0].range = f64::NAN;
        assert!(solve_position_3d(&anchors, [0.0, 0.0, 0.0], RangingConfig3d::default()).is_err());
    }
}
