/// Configuration for a Tustin-discretized first-order lead-lag compensator.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LeadLagConfig {
    pub tau_zero: f64,
    pub tau_pole: f64,
    pub dc_gain: f64,
    pub dt: f64,
}

/// Validation errors for lead-lag compensator configuration and inputs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LeadLagError {
    InvalidTauZero,
    InvalidTauPole,
    InvalidDcGain,
    InvalidDt,
    InvalidInput,
}

/// Discrete Tustin-discretized first-order lead-lag phase compensator.
#[derive(Debug, Clone, PartialEq)]
pub struct LeadLagCompensator {
    b0: f64,
    b1: f64,
    a1: f64,
    prev_u: f64,
    prev_y: f64,
}

impl LeadLagCompensator {
    /// Creates a new compensator after validating positive finite parameters.
    pub fn new(cfg: LeadLagConfig) -> Result<Self, LeadLagError> {
        if !cfg.tau_zero.is_finite() || cfg.tau_zero <= 0.0 {
            return Err(LeadLagError::InvalidTauZero);
        }
        if !cfg.tau_pole.is_finite() || cfg.tau_pole <= 0.0 {
            return Err(LeadLagError::InvalidTauPole);
        }
        if !cfg.dc_gain.is_finite() || cfg.dc_gain <= 0.0 {
            return Err(LeadLagError::InvalidDcGain);
        }
        if !cfg.dt.is_finite() || cfg.dt <= 0.0 {
            return Err(LeadLagError::InvalidDt);
        }
        let alpha = 2.0 * cfg.tau_zero / cfg.dt;
        let beta = 2.0 * cfg.tau_pole / cfg.dt;
        let a0 = beta + 1.0;
        Ok(Self {
            b0: cfg.dc_gain * (alpha + 1.0) / a0,
            b1: cfg.dc_gain * (1.0 - alpha) / a0,
            a1: (1.0 - beta) / a0,
            prev_u: 0.0,
            prev_y: 0.0,
        })
    }
}

impl LeadLagCompensator {
    /// Advances the compensator by one sample using the Tustin difference equation.
    pub fn step(&mut self, input: f64) -> Result<f64, LeadLagError> {
        if !input.is_finite() {
            return Err(LeadLagError::InvalidInput);
        }
        let output = self.b0 * input + self.b1 * self.prev_u - self.a1 * self.prev_y;
        self.prev_u = input;
        self.prev_y = output;
        Ok(output)
    }

    /// Returns the steady-state DC gain of the discrete filter.
    pub fn dc_gain(&self) -> f64 {
        (self.b0 + self.b1) / (1.0 + self.a1)
    }

    /// Resets internal input and output delay states to zero.
    pub fn reset(&mut self) {
        self.prev_u = 0.0;
        self.prev_y = 0.0;
    }
}
