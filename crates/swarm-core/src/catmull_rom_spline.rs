//! Centripetal 3D Catmull-Rom waypoint-interpolating spline evaluator.

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SplineError {
    InvalidAlpha,
    OutOfRangeT,
    NonFiniteInput,
    InsufficientWaypoints,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CatmullRomConfig {
    pub alpha: f64,
}

impl Default for CatmullRomConfig {
    fn default() -> Self {
        Self { alpha: 0.5 }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SplineSample {
    pub position: [f64; 3],
    pub tangent: [f64; 3],
}

pub fn validate_point(p: [f64; 3]) -> Result<(), SplineError> {
    if p.iter().all(|v| v.is_finite()) {
        Ok(())
    } else {
        Err(SplineError::NonFiniteInput)
    }
}

pub fn validate_config(cfg: CatmullRomConfig) -> Result<(), SplineError> {
    if cfg.alpha.is_finite() && (0.0..=1.0).contains(&cfg.alpha) {
        Ok(())
    } else {
        Err(SplineError::InvalidAlpha)
    }
}

pub fn validate_t(t: f64) -> Result<(), SplineError> {
    if t.is_finite() && (0.0..=1.0).contains(&t) {
        Ok(())
    } else {
        Err(SplineError::OutOfRangeT)
    }
}

fn knot_step(a: [f64; 3], b: [f64; 3], alpha: f64) -> f64 {
    let d2 = (b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2) + (b[2] - a[2]).powi(2);
    d2.sqrt().powf(alpha).max(1e-6)
}

fn lerp3(a: [f64; 3], b: [f64; 3], w: f64) -> [f64; 3] {
    [
        a[0] + (b[0] - a[0]) * w,
        a[1] + (b[1] - a[1]) * w,
        a[2] + (b[2] - a[2]) * w,
    ]
}

fn barry_goldman(
    p0: [f64; 3],
    p1: [f64; 3],
    p2: [f64; 3],
    p3: [f64; 3],
    t: f64,
    alpha: f64,
) -> [f64; 3] {
    let (t0, t1) = (0.0, knot_step(p0, p1, alpha));
    let (t2, t3) = (
        t1 + knot_step(p1, p2, alpha),
        t1 + knot_step(p1, p2, alpha) + knot_step(p2, p3, alpha),
    );
    let tau = t1 + t * (t2 - t1);
    let a1 = lerp3(p0, p1, (tau - t0) / (t1 - t0));
    let a2 = lerp3(p1, p2, (tau - t1) / (t2 - t1));
    let a3 = lerp3(p2, p3, (tau - t2) / (t3 - t2));
    let b1 = lerp3(a1, a2, (tau - t0) / (t2 - t0));
    let b2 = lerp3(a2, a3, (tau - t1) / (t3 - t1));
    lerp3(b1, b2, (tau - t1) / (t2 - t1))
}

pub fn evaluate_segment(
    p0: [f64; 3],
    p1: [f64; 3],
    p2: [f64; 3],
    p3: [f64; 3],
    t: f64,
    cfg: CatmullRomConfig,
) -> Result<SplineSample, SplineError> {
    validate_config(cfg)?;
    validate_t(t)?;
    for p in [p0, p1, p2, p3] {
        validate_point(p)?;
    }
    let position = barry_goldman(p0, p1, p2, p3, t, cfg.alpha);
    let eps = 1e-5;
    let t_lo = (t - eps).max(0.0);
    let t_hi = (t + eps).min(1.0);
    let p_lo = barry_goldman(p0, p1, p2, p3, t_lo, cfg.alpha);
    let p_hi = barry_goldman(p0, p1, p2, p3, t_hi, cfg.alpha);
    let inv = 1.0 / (t_hi - t_lo);
    let tangent = [
        (p_hi[0] - p_lo[0]) * inv,
        (p_hi[1] - p_lo[1]) * inv,
        (p_hi[2] - p_lo[2]) * inv,
    ];
    Ok(SplineSample { position, tangent })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn interpolates_endpoints_and_collinear_midpoint() {
        let cfg = CatmullRomConfig::default();
        let (p0, p1, p2, p3) = (
            [0.0, 0.0, 0.0],
            [1.0, 2.0, 3.0],
            [2.0, 4.0, 6.0],
            [3.0, 6.0, 9.0],
        );
        let s0 = evaluate_segment(p0, p1, p2, p3, 0.0, cfg).unwrap();
        let s1 = evaluate_segment(p0, p1, p2, p3, 1.0, cfg).unwrap();
        let sm = evaluate_segment(p0, p1, p2, p3, 0.5, cfg).unwrap();
        for i in 0..3 {
            assert!((s0.position[i] - p1[i]).abs() < 1e-9);
            assert!((s1.position[i] - p2[i]).abs() < 1e-9);
            assert!((sm.position[i] - 1.5 * (i + 1) as f64).abs() < 1e-6);
            assert!((sm.tangent[i] - (i + 1) as f64).abs() < 1e-4);
        }
    }

    #[test]
    fn rejects_invalid_inputs() {
        let p = [0.0, 0.0, 0.0];
        let q = [1.0, 0.0, 0.0];
        let cfg = CatmullRomConfig::default();
        assert_eq!(
            evaluate_segment(p, q, q, p, -0.1, cfg),
            Err(SplineError::OutOfRangeT)
        );
        assert_eq!(
            evaluate_segment(p, q, q, p, 1.1, cfg),
            Err(SplineError::OutOfRangeT)
        );
        assert_eq!(
            evaluate_segment(p, q, q, p, 0.5, CatmullRomConfig { alpha: 1.5 }),
            Err(SplineError::InvalidAlpha)
        );
        assert_eq!(
            evaluate_segment([f64::NAN, 0.0, 0.0], q, q, p, 0.5, cfg),
            Err(SplineError::NonFiniteInput)
        );
    }
}
