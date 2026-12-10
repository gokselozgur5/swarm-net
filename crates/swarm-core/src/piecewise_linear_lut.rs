//! Monotonic 1D piecewise-linear lookup table interpolator.

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BoundaryMode {
    Clamp,
    Extrapolate,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LutError {
    TooFewPoints,
    NonFiniteValue,
    NonMonotonicX,
    NonMonotonicY,
}

#[derive(Debug, Clone, PartialEq)]
pub struct PiecewiseLinearLut {
    xs: Vec<f64>,
    ys: Vec<f64>,
    mode: BoundaryMode,
}

impl PiecewiseLinearLut {
    pub fn new(points: &[(f64, f64)], mode: BoundaryMode) -> Result<Self, LutError> {
        if points.len() < 2 {
            return Err(LutError::TooFewPoints);
        }
        let mut xs = Vec::with_capacity(points.len());
        let mut ys = Vec::with_capacity(points.len());
        for (i, &(x, y)) in points.iter().enumerate() {
            if !x.is_finite() || !y.is_finite() {
                return Err(LutError::NonFiniteValue);
            }
            if i > 0 && x <= xs[i - 1] {
                return Err(LutError::NonMonotonicX);
            }
            xs.push(x);
            ys.push(y);
        }
        Ok(Self { xs, ys, mode })
    }

    pub fn lookup(&self, x: f64) -> Result<f64, LutError> {
        if !x.is_finite() {
            return Err(LutError::NonFiniteValue);
        }
        Ok(self.eval_segment(&self.xs, &self.ys, x))
    }

    pub fn inverse_lookup(&self, y: f64) -> Result<f64, LutError> {
        if !y.is_finite() {
            return Err(LutError::NonFiniteValue);
        }
        for i in 1..self.ys.len() {
            if self.ys[i] <= self.ys[i - 1] {
                return Err(LutError::NonMonotonicY);
            }
        }
        Ok(self.eval_segment(&self.ys, &self.xs, y))
    }

    fn eval_segment(&self, keys: &[f64], vals: &[f64], q: f64) -> f64 {
        let last = keys.len() - 1;
        if q <= keys[0] {
            return match self.mode {
                BoundaryMode::Clamp => vals[0],
                BoundaryMode::Extrapolate => Self::lerp(keys[0], vals[0], keys[1], vals[1], q),
            };
        }
        if q >= keys[last] {
            return match self.mode {
                BoundaryMode::Clamp => vals[last],
                BoundaryMode::Extrapolate => {
                    Self::lerp(keys[last - 1], vals[last - 1], keys[last], vals[last], q)
                }
            };
        }
        let idx = keys.partition_point(|&k| k <= q).saturating_sub(1);
        Self::lerp(keys[idx], vals[idx], keys[idx + 1], vals[idx + 1], q)
    }

    fn lerp(x0: f64, y0: f64, x1: f64, y1: f64, x: f64) -> f64 {
        y0 + (x - x0) * (y1 - y0) / (x1 - x0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_invalid_inputs() {
        assert_eq!(
            PiecewiseLinearLut::new(&[(0.0, 1.0)], BoundaryMode::Clamp),
            Err(LutError::TooFewPoints)
        );
        assert_eq!(
            PiecewiseLinearLut::new(&[(0.0, f64::NAN), (1.0, 2.0)], BoundaryMode::Clamp),
            Err(LutError::NonFiniteValue)
        );
        assert_eq!(
            PiecewiseLinearLut::new(&[(1.0, 0.0), (1.0, 2.0)], BoundaryMode::Clamp),
            Err(LutError::NonMonotonicX)
        );
    }

    #[test]
    fn clamp_and_extrapolate_modes() {
        let pts = [(0.0, 0.0), (10.0, 20.0), (20.0, 60.0)];
        let clamped = PiecewiseLinearLut::new(&pts, BoundaryMode::Clamp).unwrap();
        assert_eq!(clamped.lookup(-5.0), Ok(0.0));
        assert_eq!(clamped.lookup(25.0), Ok(60.0));
        assert!((clamped.lookup(15.0).unwrap() - 40.0).abs() < 1e-12);

        let extrap = PiecewiseLinearLut::new(&pts, BoundaryMode::Extrapolate).unwrap();
        assert!((extrap.lookup(-5.0).unwrap() - (-10.0)).abs() < 1e-12);
        assert!((extrap.lookup(25.0).unwrap() - 80.0).abs() < 1e-12);
    }

    #[test]
    fn inverse_lookup_and_non_monotonic_y() {
        let ocv = PiecewiseLinearLut::new(
            &[(0.0, 3.2), (50.0, 3.8), (100.0, 4.2)],
            BoundaryMode::Clamp,
        )
        .unwrap();
        assert!((ocv.inverse_lookup(3.5).unwrap() - 25.0).abs() < 1e-12);
        assert_eq!(ocv.lookup(f64::INFINITY), Err(LutError::NonFiniteValue));

        let flat = PiecewiseLinearLut::new(&[(0.0, 1.0), (1.0, 1.0)], BoundaryMode::Clamp).unwrap();
        assert_eq!(flat.inverse_lookup(1.0), Err(LutError::NonMonotonicY));
    }
}
