//! Lightweight 2-state constant-velocity alpha-beta tracking filter.

/// Errors returned by [`AlphaBetaTracker`] operations.
#[derive(Debug, Clone, PartialEq)]
pub enum AlphaBetaError {
    InvalidAlpha(f64),
    InvalidBeta(f64),
    InvalidDt(f64),
    NonFiniteInput(&'static str),
}

/// Tuning gains for the alpha-beta tracker.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AlphaBetaConfig {
    pub alpha: f64,
    pub beta: f64,
}

impl AlphaBetaConfig {
    /// Validate that `alpha` and `beta` are finite and in `(0.0, 1.0]`.
    pub fn validate(&self) -> Result<(), AlphaBetaError> {
        if !self.alpha.is_finite() || self.alpha <= 0.0 || self.alpha > 1.0 {
            return Err(AlphaBetaError::InvalidAlpha(self.alpha));
        }
        if !self.beta.is_finite() || self.beta <= 0.0 || self.beta > 1.0 {
            return Err(AlphaBetaError::InvalidBeta(self.beta));
        }
        Ok(())
    }
}

/// Current 2-state estimate of position and velocity.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AlphaBetaState {
    pub position: f64,
    pub velocity: f64,
}

/// Constant-velocity alpha-beta tracking filter.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AlphaBetaTracker {
    config: AlphaBetaConfig,
    state: AlphaBetaState,
    initialized: bool,
}

impl AlphaBetaTracker {
    /// Create a tracker from explicit `alpha` and `beta` gains.
    pub fn new(config: AlphaBetaConfig) -> Result<Self, AlphaBetaError> {
        config.validate()?;
        Ok(Self {
            config,
            state: AlphaBetaState {
                position: 0.0,
                velocity: 0.0,
            },
            initialized: false,
        })
    }

    /// Create a tracker using Benedict-Bordner optimal `beta = alpha^2 / (2 - alpha)`.
    pub fn benedict_bordner(alpha: f64) -> Result<Self, AlphaBetaError> {
        if !alpha.is_finite() || alpha <= 0.0 || alpha > 1.0 {
            return Err(AlphaBetaError::InvalidAlpha(alpha));
        }
        let beta = (alpha * alpha) / (2.0 - alpha);
        Self::new(AlphaBetaConfig { alpha, beta })
    }

    /// Return the current state estimate.
    pub fn state(&self) -> AlphaBetaState {
        self.state
    }

    /// Predict state forward by `dt` seconds without a measurement.
    pub fn predict(&self, dt: f64) -> Result<AlphaBetaState, AlphaBetaError> {
        if !dt.is_finite() || dt <= 0.0 {
            return Err(AlphaBetaError::InvalidDt(dt));
        }
        Ok(AlphaBetaState {
            position: self.state.position + self.state.velocity * dt,
            velocity: self.state.velocity,
        })
    }

    /// Update the filter with a new position `measurement` after `dt` seconds.
    pub fn update(&mut self, measurement: f64, dt: f64) -> Result<AlphaBetaState, AlphaBetaError> {
        if !measurement.is_finite() {
            return Err(AlphaBetaError::NonFiniteInput("measurement"));
        }
        if !dt.is_finite() || dt <= 0.0 {
            return Err(AlphaBetaError::InvalidDt(dt));
        }
        if !self.initialized {
            self.state = AlphaBetaState {
                position: measurement,
                velocity: 0.0,
            };
            self.initialized = true;
            return Ok(self.state);
        }
        let pred = self.predict(dt)?;
        let residual = measurement - pred.position;
        self.state = AlphaBetaState {
            position: pred.position + self.config.alpha * residual,
            velocity: pred.velocity + (self.config.beta / dt) * residual,
        };
        Ok(self.state)
    }

    /// Predict `steps` ahead at fixed step `dt` seconds.
    pub fn lookahead(&self, steps: usize, dt: f64) -> Result<AlphaBetaState, AlphaBetaError> {
        if !dt.is_finite() || dt <= 0.0 {
            return Err(AlphaBetaError::InvalidDt(dt));
        }
        Ok(AlphaBetaState {
            position: self.state.position + self.state.velocity * (steps as f64) * dt,
            velocity: self.state.velocity,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_invalid_config_and_dt() {
        assert!(AlphaBetaTracker::new(AlphaBetaConfig {
            alpha: 0.0,
            beta: 0.1
        })
        .is_err());
        assert!(AlphaBetaTracker::new(AlphaBetaConfig {
            alpha: 1.1,
            beta: 0.1
        })
        .is_err());
        assert!(AlphaBetaTracker::new(AlphaBetaConfig {
            alpha: f64::NAN,
            beta: 0.1
        })
        .is_err());
        assert!(AlphaBetaTracker::benedict_bordner(f64::INFINITY).is_err());
        let mut tracker = AlphaBetaTracker::benedict_bordner(0.5).unwrap();
        assert!(tracker.update(1.0, 0.0).is_err());
        assert!(tracker.update(f64::NAN, 0.1).is_err());
        assert!(tracker.predict(-0.1).is_err());
        assert!(tracker.lookahead(3, 0.0).is_err());
    }

    #[test]
    fn tracks_constant_velocity_and_lookahead() {
        let mut tracker = AlphaBetaTracker::benedict_bordner(0.4).unwrap();
        let dt = 0.5;
        let vel = 4.0;
        for step in 0..40 {
            let pos = vel * (step as f64) * dt;
            tracker.update(pos, dt).unwrap();
        }
        let st = tracker.state();
        assert!((st.velocity - vel).abs() < 0.05);
        let future = tracker.lookahead(4, dt).unwrap();
        assert!((future.position - (st.position + vel * 2.0)).abs() < 0.1);
    }
}
