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

#[cfg(test)]
mod tests {
    use super::*;

    fn default_cfg() -> LeadLagConfig {
        LeadLagConfig {
            tau_zero: 0.2,
            tau_pole: 0.05,
            dc_gain: 2.0,
            dt: 0.01,
        }
    }

    #[test]
    fn rejects_invalid_config_and_input() {
        let mut bad = default_cfg();
        bad.tau_zero = 0.0;
        assert_eq!(
            LeadLagCompensator::new(bad),
            Err(LeadLagError::InvalidTauZero)
        );
        bad = default_cfg();
        bad.tau_pole = f64::NAN;
        assert_eq!(
            LeadLagCompensator::new(bad),
            Err(LeadLagError::InvalidTauPole)
        );
        bad = default_cfg();
        bad.dc_gain = -1.0;
        assert_eq!(
            LeadLagCompensator::new(bad),
            Err(LeadLagError::InvalidDcGain)
        );
        bad = default_cfg();
        bad.dt = f64::INFINITY;
        assert_eq!(LeadLagCompensator::new(bad), Err(LeadLagError::InvalidDt));
        let mut comp = LeadLagCompensator::new(default_cfg()).unwrap();
        assert_eq!(comp.step(f64::NAN), Err(LeadLagError::InvalidInput));
    }

    #[test]
    fn lead_step_response_and_steady_state_dc_gain() {
        let mut comp = LeadLagCompensator::new(default_cfg()).unwrap();
        assert!((comp.dc_gain() - 2.0).abs() < 1e-12);
        let first = comp.step(1.0).unwrap();
        assert!(first > 2.0);
        let mut y = first;
        for _ in 0..200 {
            y = comp.step(1.0).unwrap();
        }
        assert!((y - 2.0).abs() < 1e-6);
        comp.reset();
        assert!((comp.step(1.0).unwrap() - first).abs() < 1e-12);
    }
}
