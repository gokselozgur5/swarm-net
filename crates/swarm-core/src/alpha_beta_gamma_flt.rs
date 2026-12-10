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
        Ok(Self {
            config,
            state: initial,
        })
    }

    pub fn state(&self) -> AbgState {
        self.state
    }

    pub fn predict(&self, dt: f64) -> Result<AbgState, AbgError> {
        if !dt.is_finite() {
            return Err(AbgError::NonFiniteInput);
        }
        if dt <= 0.0 {
            return Err(AbgError::NonPositiveDt);
        }
        let s = self.state;
        Ok(AbgState {
            pos: s.pos + s.vel * dt + 0.5 * s.acc * dt * dt,
            vel: s.vel + s.acc * dt,
            acc: s.acc,
        })
    }

    pub fn update(&mut self, measurement: f64, dt: f64) -> Result<AbgUpdate, AbgError> {
        if !measurement.is_finite() {
            return Err(AbgError::NonFiniteInput);
        }
        let pred = self.predict(dt)?;
        let residual = measurement - pred.pos;
        let next = AbgState {
            pos: pred.pos + self.config.alpha * residual,
            vel: pred.vel + (self.config.beta / dt) * residual,
            acc: pred.acc + (2.0 * self.config.gamma / (dt * dt)) * residual,
        };
        self.state = next;
        Ok(AbgUpdate {
            state: next,
            residual,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_invalid_gains_and_non_finite_init() {
        let bad_a = AbgConfig {
            alpha: 0.0,
            beta: 0.1,
            gamma: 0.01,
        };
        assert_eq!(
            AlphaBetaGammaFlt::new(bad_a, AbgState::default()),
            Err(AbgError::InvalidGain)
        );
        let bad_g = AbgConfig {
            alpha: 0.5,
            beta: 0.1,
            gamma: f64::NAN,
        };
        assert_eq!(
            AlphaBetaGammaFlt::new(bad_g, AbgState::default()),
            Err(AbgError::InvalidGain)
        );
        let ok_cfg = AbgConfig {
            alpha: 0.5,
            beta: 0.2,
            gamma: 0.05,
        };
        let bad_init = AbgState {
            pos: f64::INFINITY,
            vel: 0.0,
            acc: 0.0,
        };
        assert_eq!(
            AlphaBetaGammaFlt::new(ok_cfg, bad_init),
            Err(AbgError::NonFiniteInput)
        );
    }

    #[test]
    fn rejects_bad_dt_and_measurement() {
        let cfg = AbgConfig {
            alpha: 0.5,
            beta: 0.2,
            gamma: 0.05,
        };
        let mut flt = AlphaBetaGammaFlt::new(cfg, AbgState::default()).unwrap();
        assert_eq!(flt.predict(0.0), Err(AbgError::NonPositiveDt));
        assert_eq!(flt.predict(f64::NAN), Err(AbgError::NonFiniteInput));
        assert_eq!(
            flt.update(f64::NEG_INFINITY, 1.0),
            Err(AbgError::NonFiniteInput)
        );
    }

    #[test]
    fn tracks_constant_acceleration_with_residual() {
        let cfg = AbgConfig {
            alpha: 0.5,
            beta: 0.4,
            gamma: 0.1,
        };
        let mut flt = AlphaBetaGammaFlt::new(cfg, AbgState::default()).unwrap();
        let dt = 0.5;
        let mut last_res = f64::MAX;
        for k in 1..=25 {
            let t = (k as f64) * dt;
            let meas = 0.5 * 2.0 * t * t;
            let upd = flt.update(meas, dt).unwrap();
            last_res = upd.residual.abs();
        }
        assert!(last_res < 0.5, "residual did not converge: {last_res}");
        assert!((flt.state().acc - 2.0).abs() < 0.5);
    }
}
