//! 3D cubic Bezier trajectory evaluator with curvature and arc length.

/// Validation errors for 3D cubic Bezier trajectory evaluation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BezierError {
    /// A control point coordinate is NaN or infinite.
    NonFiniteControlPoint,
    /// Parameter `t` is NaN, infinite, or outside `[0.0, 1.0]`.
    InvalidParameter,
    /// Arc-length subdivision count must be at least 2 and even.
    InvalidSteps,
}

/// Evaluated state along a 3D cubic Bezier curve at parameter `t`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BezierSample {
    pub position: [f64; 3],
    pub velocity: [f64; 3],
    pub curvature: f64,
}

/// 3D cubic Bezier curve defined by four control points.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CubicBezier3D {
    pub p0: [f64; 3],
    pub p1: [f64; 3],
    pub p2: [f64; 3],
    pub p3: [f64; 3],
}

impl CubicBezier3D {
    /// Creates a new 3D cubic Bezier curve after validating finite coordinates.
    pub fn new(
        p0: [f64; 3],
        p1: [f64; 3],
        p2: [f64; 3],
        p3: [f64; 3],
    ) -> Result<Self, BezierError> {
        for pt in [p0, p1, p2, p3] {
            if !pt.iter().all(|v| v.is_finite()) {
                return Err(BezierError::NonFiniteControlPoint);
            }
        }
        Ok(Self { p0, p1, p2, p3 })
    }

    fn validate_t(t: f64) -> Result<(), BezierError> {
        if !t.is_finite() || !(0.0..=1.0).contains(&t) {
            return Err(BezierError::InvalidParameter);
        }
        Ok(())
    }

    /// Evaluates the 3D position at parameter `t`.
    pub fn position(&self, t: f64) -> Result<[f64; 3], BezierError> {
        Self::validate_t(t)?;
        let u = 1.0 - t;
        let (b0, b1, b2, b3) = (u * u * u, 3.0 * u * u * t, 3.0 * u * t * t, t * t * t);
        Ok(std::array::from_fn(|i| {
            b0 * self.p0[i] + b1 * self.p1[i] + b2 * self.p2[i] + b3 * self.p3[i]
        }))
    }

    /// Evaluates the first derivative (tangent velocity) at parameter `t`.
    pub fn velocity(&self, t: f64) -> Result<[f64; 3], BezierError> {
        Self::validate_t(t)?;
        let u = 1.0 - t;
        let (c0, c1, c2) = (3.0 * u * u, 6.0 * u * t, 3.0 * t * t);
        Ok(std::array::from_fn(|i| {
            c0 * (self.p1[i] - self.p0[i])
                + c1 * (self.p2[i] - self.p1[i])
                + c2 * (self.p3[i] - self.p2[i])
        }))
    }

    /// Evaluates the second derivative (acceleration) at parameter `t`.
    pub fn acceleration(&self, t: f64) -> Result<[f64; 3], BezierError> {
        Self::validate_t(t)?;
        let u = 1.0 - t;
        Ok(std::array::from_fn(|i| {
            6.0 * u * (self.p2[i] - 2.0 * self.p1[i] + self.p0[i])
                + 6.0 * t * (self.p3[i] - 2.0 * self.p2[i] + self.p1[i])
        }))
    }

    /// Evaluates position, velocity, and curvature kappa at parameter `t`.
    pub fn sample(&self, t: f64) -> Result<BezierSample, BezierError> {
        let position = self.position(t)?;
        let v = self.velocity(t)?;
        let a = self.acceleration(t)?;
        let cross = [
            v[1] * a[2] - v[2] * a[1],
            v[2] * a[0] - v[0] * a[2],
            v[0] * a[1] - v[1] * a[0],
        ];
        let v_norm = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
        let c_norm = (cross[0] * cross[0] + cross[1] * cross[1] + cross[2] * cross[2]).sqrt();
        let curvature = if v_norm > 1e-12 {
            c_norm / v_norm.powi(3)
        } else {
            0.0
        };
        Ok(BezierSample {
            position,
            velocity: v,
            curvature,
        })
    }

    /// Approximates total arc length using composite Simpson's rule.
    pub fn arc_length(&self, steps: usize) -> Result<f64, BezierError> {
        if steps < 2 || steps % 2 != 0 {
            return Err(BezierError::InvalidSteps);
        }
        let h = 1.0 / steps as f64;
        let mut sum = 0.0;
        for k in 0..=steps {
            let v = self.velocity(k as f64 * h)?;
            let speed = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
            let weight = if k == 0 || k == steps {
                1.0
            } else if k % 2 == 1 {
                4.0
            } else {
                2.0
            };
            sum += weight * speed;
        }
        Ok(sum * h / 3.0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_non_finite_and_invalid_params() {
        assert_eq!(
            CubicBezier3D::new([f64::NAN, 0.0, 0.0], [0.0; 3], [0.0; 3], [1.0; 3]),
            Err(BezierError::NonFiniteControlPoint)
        );
        let c = CubicBezier3D::new([0.0; 3], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0], [3.0, 0.0, 0.0])
            .unwrap();
        assert_eq!(c.position(-0.1), Err(BezierError::InvalidParameter));
        assert_eq!(c.position(1.1), Err(BezierError::InvalidParameter));
        assert_eq!(
            c.position(f64::INFINITY),
            Err(BezierError::InvalidParameter)
        );
        assert_eq!(c.arc_length(3), Err(BezierError::InvalidSteps));
        assert_eq!(c.arc_length(0), Err(BezierError::InvalidSteps));
    }

    #[test]
    fn straight_line_endpoints_zero_curvature_and_exact_length() {
        let c = CubicBezier3D::new(
            [0.0, 0.0, 0.0],
            [1.0, 2.0, 2.0],
            [2.0, 4.0, 4.0],
            [3.0, 6.0, 6.0],
        )
        .unwrap();
        assert_eq!(c.position(0.0).unwrap(), [0.0, 0.0, 0.0]);
        assert_eq!(c.position(1.0).unwrap(), [3.0, 6.0, 6.0]);
        let s = c.sample(0.5).unwrap();
        assert!(s.curvature.abs() < 1e-12);
        assert!((c.arc_length(10).unwrap() - 9.0).abs() < 1e-9);
    }

    #[test]
    fn curved_3d_path_has_positive_curvature() {
        let c = CubicBezier3D::new(
            [0.0, 0.0, 0.0],
            [0.0, 2.0, 0.0],
            [2.0, 2.0, 1.0],
            [2.0, 0.0, 2.0],
        )
        .unwrap();
        let s = c.sample(0.5).unwrap();
        assert!(s.curvature > 0.0);
        assert!(c.arc_length(20).unwrap() > (2.0_f64.powi(2) + 2.0_f64.powi(2)).sqrt());
    }
}
