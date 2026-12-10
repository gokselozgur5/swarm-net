//! Fixed-gain 1D alpha-beta-gamma constant-acceleration kinematic tracker.

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AbgConfig {
    pub alpha: f64,
    pub beta: f64,
    pub gamma: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct AbgState {
    pub pos: f64,
    pub vel: f64,
    pub acc: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AbgUpdate {
    pub state: AbgState,
    pub residual: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AbgError {
    InvalidGain,
    NonFiniteInput,
    NonPositiveDt,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AlphaBetaGammaFlt {
    config: AbgConfig,
    state: AbgState,
}

impl AlphaBetaGammaFlt {
    pub fn new(config: AbgConfig, initial: AbgState) -> Result<Self, AbgError> {
        let valid_a = config.alpha.is_finite() && config.alpha > 0.0 && config.alpha <= 1.0;
        let valid_b = config.beta.is_finite() && config.beta >= 0.0 && config.beta <= 2.0;
        let valid_g = config.gamma.is_finite() && config.gamma >= 0.0 && config.gamma <= 2.0;
        if !(valid_a && valid_b && valid_g) {
            return Err(AbgError::InvalidGain);
        }
        if !(initial.pos.is_finite() && initial.vel.is_finite() && initial.acc.is_finite()) {
            return Err(AbgError::NonFiniteInput);
        }
        Ok(Self { config, state: initial })
    }

    pub fn state(&self) -> AbgState {
        self.state
    }
}
