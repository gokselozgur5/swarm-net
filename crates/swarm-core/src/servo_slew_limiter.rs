#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ServoSlewError {
    NonFiniteInput,
    InvalidBounds,
    NonPositiveRate,
    NonPositiveDt,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ServoSlewConfig {
    pub min_deflection: f64,
    pub max_deflection: f64,
    pub max_pos_rate: f64,
    pub max_neg_rate: f64,
}

impl ServoSlewConfig {
    pub fn validate(&self) -> Result<(), ServoSlewError> {
        let vals = [
            self.min_deflection,
            self.max_deflection,
            self.max_pos_rate,
            self.max_neg_rate,
        ];
        if vals.iter().any(|v| !v.is_finite()) {
            return Err(ServoSlewError::NonFiniteInput);
        }
        if self.min_deflection > self.max_deflection {
            return Err(ServoSlewError::InvalidBounds);
        }
        if self.max_pos_rate <= 0.0 || self.max_neg_rate <= 0.0 {
            return Err(ServoSlewError::NonPositiveRate);
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ServoSlewState {
    pub position: f64,
    pub rate_saturated: bool,
    pub pos_saturated: bool,
    pub sat_duration_s: f64,
}

#[derive(Debug, Clone)]
pub struct ServoSlewLimiter {
    config: ServoSlewConfig,
    state: ServoSlewState,
}

impl ServoSlewLimiter {
    pub fn new(config: ServoSlewConfig, initial_pos: f64) -> Result<Self, ServoSlewError> {
        config.validate()?;
        if !initial_pos.is_finite() {
            return Err(ServoSlewError::NonFiniteInput);
        }
        let clamped = initial_pos.clamp(config.min_deflection, config.max_deflection);
        let pos_sat = (clamped - initial_pos).abs() > 0.0;
        Ok(Self {
            config,
            state: ServoSlewState {
                position: clamped,
                rate_saturated: false,
                pos_saturated: pos_sat,
                sat_duration_s: 0.0,
            },
        })
    }

    pub fn state(&self) -> ServoSlewState {
        self.state
    }

    pub fn step(&mut self, target: f64, dt_s: f64) -> Result<ServoSlewState, ServoSlewError> {
        if !target.is_finite() || !dt_s.is_finite() {
            return Err(ServoSlewError::NonFiniteInput);
        }
        if dt_s <= 0.0 {
            return Err(ServoSlewError::NonPositiveDt);
        }
        let clamped_target = target.clamp(self.config.min_deflection, self.config.max_deflection);
        let delta = clamped_target - self.state.position;
        let max_up = self.config.max_pos_rate * dt_s;
        let max_down = self.config.max_neg_rate * dt_s;
        let limited_delta = delta.clamp(-max_down, max_up);
        let rate_sat = (delta - limited_delta).abs() > 1e-12;
        let next_pos = (self.state.position + limited_delta)
            .clamp(self.config.min_deflection, self.config.max_deflection);
        let pos_sat = (target - clamped_target).abs() > 1e-12
            || (next_pos <= self.config.min_deflection + 1e-12
                && target <= self.config.min_deflection)
            || (next_pos >= self.config.max_deflection - 1e-12
                && target >= self.config.max_deflection);
        let sat_duration_s = if rate_sat || pos_sat {
            self.state.sat_duration_s + dt_s
        } else {
            0.0
        };
        self.state = ServoSlewState {
            position: next_pos,
            rate_saturated: rate_sat,
            pos_saturated: pos_sat,
            sat_duration_s,
        };
        Ok(self.state)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cfg() -> ServoSlewConfig {
        ServoSlewConfig {
            min_deflection: -15.0,
            max_deflection: 20.0,
            max_pos_rate: 10.0,
            max_neg_rate: 5.0,
        }
    }

    #[test]
    fn rejects_invalid_configs_and_inputs() {
        let bad_bounds = ServoSlewConfig {
            min_deflection: 10.0,
            max_deflection: 5.0,
            ..cfg()
        };
        assert_eq!(bad_bounds.validate(), Err(ServoSlewError::InvalidBounds));
        let bad_rate = ServoSlewConfig {
            max_neg_rate: 0.0,
            ..cfg()
        };
        assert_eq!(bad_rate.validate(), Err(ServoSlewError::NonPositiveRate));
        let mut lim = ServoSlewLimiter::new(cfg(), 0.0).unwrap();
        assert_eq!(lim.step(f64::NAN, 0.1), Err(ServoSlewError::NonFiniteInput));
        assert_eq!(lim.step(1.0, 0.0), Err(ServoSlewError::NonPositiveDt));
    }

    #[test]
    fn enforces_asymmetric_slew_and_saturation_timer() {
        let mut lim = ServoSlewLimiter::new(cfg(), 0.0).unwrap();
        let s1 = lim.step(15.0, 1.0).unwrap();
        assert!((s1.position - 10.0).abs() < 1e-9 && s1.rate_saturated && !s1.pos_saturated);
        assert!((s1.sat_duration_s - 1.0).abs() < 1e-9);
        let s2 = lim.step(0.0, 1.0).unwrap();
        assert!((s2.position - 5.0).abs() < 1e-9 && s2.rate_saturated);
        assert!((s2.sat_duration_s - 2.0).abs() < 1e-9);
        let s3 = lim.step(5.0, 0.5).unwrap();
        assert!(!s3.rate_saturated && !s3.pos_saturated && s3.sat_duration_s == 0.0);
    }

    #[test]
    fn clamps_position_and_tracks_pos_saturation() {
        let mut lim = ServoSlewLimiter::new(cfg(), 18.0).unwrap();
        let s = lim.step(30.0, 1.0).unwrap();
        assert!((s.position - 20.0).abs() < 1e-9 && s.pos_saturated && s.sat_duration_s > 0.0);
    }
}
