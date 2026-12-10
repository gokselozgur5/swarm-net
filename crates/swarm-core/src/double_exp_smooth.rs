//! Holt's linear double exponential smoothing forecaster.

/// Errors returned by [`DoubleExpSmooth`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DoubleExpError {
    InvalidAlpha,
    InvalidBeta,
    NonFiniteSample,
}

/// Holt linear double exponential smoothing state and parameters.
#[derive(Debug, Clone, PartialEq)]
pub struct DoubleExpSmooth {
    alpha: f64,
    beta: f64,
    pub level: f64,
    pub trend: f64,
    pub initialized: bool,
    pub count: usize,
}

impl DoubleExpSmooth {
    /// Creates a new forecaster with `alpha` and `beta` in `(0.0, 1.0]`.
    pub fn new(alpha: f64, beta: f64) -> Result<Self, DoubleExpError> {
        if !alpha.is_finite() || alpha <= 0.0 || alpha > 1.0 {
            return Err(DoubleExpError::InvalidAlpha);
        }
        if !beta.is_finite() || beta <= 0.0 || beta > 1.0 {
            return Err(DoubleExpError::InvalidBeta);
        }
        Ok(Self {
            alpha,
            beta,
            level: 0.0,
            trend: 0.0,
            initialized: false,
            count: 0,
        })
    }

    /// Updates level and trend with a finite sample, returning `(level, trend)`.
    pub fn update(&mut self, sample: f64) -> Result<(f64, f64), DoubleExpError> {
        if !sample.is_finite() {
            return Err(DoubleExpError::NonFiniteSample);
        }
        if self.count == 0 {
            self.level = sample;
            self.trend = 0.0;
            self.initialized = true;
            self.count = 1;
        } else if self.count == 1 {
            self.trend = sample - self.level;
            self.level = sample;
            self.count = 2;
        } else {
            let prev_level = self.level;
            self.level = self.alpha * sample + (1.0 - self.alpha) * (prev_level + self.trend);
            self.trend = self.beta * (self.level - prev_level) + (1.0 - self.beta) * self.trend;
            self.count += 1;
        }
        Ok((self.level, self.trend))
    }

    /// Forecasts `steps` ahead from the current level and trend.
    pub fn forecast(&self, steps: usize) -> Option<f64> {
        if self.count == 0 {
            None
        } else {
            Some(self.level + self.trend * steps as f64)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_invalid_params_and_samples() {
        assert_eq!(
            DoubleExpSmooth::new(0.0, 0.5),
            Err(DoubleExpError::InvalidAlpha)
        );
        assert_eq!(
            DoubleExpSmooth::new(1.1, 0.5),
            Err(DoubleExpError::InvalidAlpha)
        );
        assert_eq!(
            DoubleExpSmooth::new(f64::NAN, 0.5),
            Err(DoubleExpError::InvalidAlpha)
        );
        assert_eq!(
            DoubleExpSmooth::new(0.5, 0.0),
            Err(DoubleExpError::InvalidBeta)
        );
        assert_eq!(
            DoubleExpSmooth::new(0.5, f64::INFINITY),
            Err(DoubleExpError::InvalidBeta)
        );
        let mut f = DoubleExpSmooth::new(0.5, 0.5).unwrap();
        assert_eq!(f.forecast(1), None);
        assert_eq!(f.update(f64::NAN), Err(DoubleExpError::NonFiniteSample));
        assert_eq!(
            f.update(f64::INFINITY),
            Err(DoubleExpError::NonFiniteSample)
        );
    }

    #[test]
    fn tracks_linear_trend_and_forecasts() {
        let mut f = DoubleExpSmooth::new(0.5, 0.4).unwrap();
        assert_eq!(f.update(10.0), Ok((10.0, 0.0)));
        assert!(f.initialized);
        assert_eq!(f.update(12.0), Ok((12.0, 2.0)));
        let (lvl, trd) = f.update(14.0).unwrap();
        assert!((lvl - 14.0).abs() < 1e-12);
        assert!((trd - 2.0).abs() < 1e-12);
        assert!((f.forecast(3).unwrap() - 20.0).abs() < 1e-12);
    }
}
