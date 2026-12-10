//! Two-parameter Recursive Least Squares (RLS) online estimator.

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RlsError {
    InvalidForgettingFactor,
    InvalidInitialCovariance,
    NonFiniteInput,
}

#[derive(Debug, Clone, Copy)]
pub struct RlsConfig {
    pub forgetting_factor: f64,
    pub initial_p: f64,
}

impl Default for RlsConfig {
    fn default() -> Self {
        Self {
            forgetting_factor: 0.98,
            initial_p: 100.0,
        }
    }
}

#[derive(Debug, Clone)]
pub struct RlsParamEstimator {
    lambda: f64,
    theta: [f64; 2],
    p: [[f64; 2]; 2],
    updates: usize,
}

impl RlsParamEstimator {
    pub fn new(config: RlsConfig) -> Result<Self, RlsError> {
        let lam = config.forgetting_factor;
        if !lam.is_finite() || lam <= 0.0 || lam > 1.0 {
            return Err(RlsError::InvalidForgettingFactor);
        }
        let p0 = config.initial_p;
        if !p0.is_finite() || p0 <= 0.0 {
            return Err(RlsError::InvalidInitialCovariance);
        }
        Ok(Self {
            lambda: lam,
            theta: [0.0, 0.0],
            p: [[p0, 0.0], [0.0, p0]],
            updates: 0,
        })
    }

    pub fn theta(&self) -> [f64; 2] {
        self.theta
    }

    pub fn covariance(&self) -> [[f64; 2]; 2] {
        self.p
    }

    pub fn updates(&self) -> usize {
        self.updates
    }
}
