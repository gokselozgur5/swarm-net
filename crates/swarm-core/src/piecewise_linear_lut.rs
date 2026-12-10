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
}
