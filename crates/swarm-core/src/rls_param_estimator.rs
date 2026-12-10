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

    pub fn predict(&self, phi: [f64; 2]) -> f64 {
        phi[0] * self.theta[0] + phi[1] * self.theta[1]
    }

    pub fn update(&mut self, phi: [f64; 2], y: f64) -> Result<[f64; 2], RlsError> {
        if !phi[0].is_finite() || !phi[1].is_finite() || !y.is_finite() {
            return Err(RlsError::NonFiniteInput);
        }
        let p_phi = [
            self.p[0][0] * phi[0] + self.p[0][1] * phi[1],
            self.p[1][0] * phi[0] + self.p[1][1] * phi[1],
        ];
        let denom = self.lambda + phi[0] * p_phi[0] + phi[1] * p_phi[1];
        let k = [p_phi[0] / denom, p_phi[1] / denom];
        let err = y - self.predict(phi);
        self.theta[0] += k[0] * err;
        self.theta[1] += k[1] * err;
        let inv_lam = 1.0 / self.lambda;
        for i in 0..2 {
            for j in 0..2 {
                self.p[i][j] = (self.p[i][j] - k[i] * p_phi[j]) * inv_lam;
            }
        }
        self.updates += 1;
        Ok(self.theta)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_invalid_config_and_non_finite_inputs() {
        assert_eq!(
            RlsParamEstimator::new(RlsConfig {
                forgetting_factor: 0.0,
                initial_p: 10.0
            })
            .unwrap_err(),
            RlsError::InvalidForgettingFactor
        );
        assert_eq!(
            RlsParamEstimator::new(RlsConfig {
                forgetting_factor: 1.05,
                initial_p: 10.0
            })
            .unwrap_err(),
            RlsError::InvalidForgettingFactor
        );
        assert_eq!(
            RlsParamEstimator::new(RlsConfig {
                forgetting_factor: 0.98,
                initial_p: -1.0
            })
            .unwrap_err(),
            RlsError::InvalidInitialCovariance
        );
        let mut est = RlsParamEstimator::new(RlsConfig::default()).unwrap();
        assert_eq!(
            est.update([f64::NAN, 1.0], 0.0).unwrap_err(),
            RlsError::NonFiniteInput
        );
        assert_eq!(
            est.update([1.0, 1.0], f64::INFINITY).unwrap_err(),
            RlsError::NonFiniteInput
        );
    }

    #[test]
    fn identifies_two_parameter_linear_model() {
        let mut est = RlsParamEstimator::new(RlsConfig {
            forgetting_factor: 0.99,
            initial_p: 100.0,
        })
        .unwrap();
        for i in 1..=40 {
            let x1 = i as f64 * 0.1;
            let x2 = (i as f64 * 0.3).sin();
            let y = 2.5 * x1 - 1.2 * x2;
            est.update([x1, x2], y).unwrap();
        }
        let theta = est.theta();
        assert!((theta[0] - 2.5).abs() < 1e-3);
        assert!((theta[1] + 1.2).abs() < 1e-3);
        assert_eq!(est.updates(), 40);
    }
}
