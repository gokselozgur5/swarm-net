//! Multirotor touchdown and landed state-machine detector.

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LandState {
    Airborne,
    GroundContact,
    MaybeLanded,
    Landed,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LandDetectorError {
    InvalidConfig(&'static str),
    InvalidSample(&'static str),
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LandDetectorConfig {
    pub max_vz_mps: f64,
    pub max_vxy_mps: f64,
    pub max_throttle: f64,
    pub ground_contact_dwell_s: f64,
    pub maybe_landed_dwell_s: f64,
    pub landed_dwell_s: f64,
}

impl Default for LandDetectorConfig {
    fn default() -> Self {
        Self {
            max_vz_mps: 0.35,
            max_vxy_mps: 0.45,
            max_throttle: 0.25,
            ground_contact_dwell_s: 0.25,
            maybe_landed_dwell_s: 0.50,
            landed_dwell_s: 0.75,
        }
    }
}

impl LandDetectorConfig {
    pub fn validate(&self) -> Result<(), LandDetectorError> {
        let checks = [
            (self.max_vz_mps, "max_vz_mps must be finite and positive"),
            (self.max_vxy_mps, "max_vxy_mps must be finite and positive"),
            (
                self.max_throttle,
                "max_throttle must be finite and positive",
            ),
            (
                self.ground_contact_dwell_s,
                "ground_contact_dwell_s must be finite and positive",
            ),
            (
                self.maybe_landed_dwell_s,
                "maybe_landed_dwell_s must be finite and positive",
            ),
            (
                self.landed_dwell_s,
                "landed_dwell_s must be finite and positive",
            ),
        ];
        for (val, msg) in checks {
            if !val.is_finite() || val <= 0.0 {
                return Err(LandDetectorError::InvalidConfig(msg));
            }
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy)]
pub struct TouchdownLandDetector {
    config: LandDetectorConfig,
    state: LandState,
    dwell_s: f64,
}

impl TouchdownLandDetector {
    pub fn new(config: LandDetectorConfig) -> Result<Self, LandDetectorError> {
        config.validate()?;
        Ok(Self {
            config,
            state: LandState::Airborne,
            dwell_s: 0.0,
        })
    }

    pub fn state(&self) -> LandState {
        self.state
    }

    pub fn reset(&mut self) {
        self.state = LandState::Airborne;
        self.dwell_s = 0.0;
    }

    pub fn update(
        &mut self,
        vz_mps: f64,
        vxy_mps: f64,
        throttle: f64,
        dt_s: f64,
    ) -> Result<LandState, LandDetectorError> {
        if !vz_mps.is_finite() || !vxy_mps.is_finite() || !throttle.is_finite() {
            return Err(LandDetectorError::InvalidSample(
                "sensor sample must be finite",
            ));
        }
        if !dt_s.is_finite() || dt_s <= 0.0 {
            return Err(LandDetectorError::InvalidSample(
                "dt_s must be finite and positive",
            ));
        }
        let in_envelope = vz_mps.abs() <= self.config.max_vz_mps
            && vxy_mps <= self.config.max_vxy_mps
            && throttle <= self.config.max_throttle;
        if !in_envelope {
            self.reset();
            return Ok(self.state);
        }
        self.dwell_s += dt_s;
        let t_gc = self.config.ground_contact_dwell_s;
        let t_ml = t_gc + self.config.maybe_landed_dwell_s;
        let t_ld = t_ml + self.config.landed_dwell_s;
        self.state = if self.dwell_s >= t_ld {
            LandState::Landed
        } else if self.dwell_s >= t_ml {
            LandState::MaybeLanded
        } else if self.dwell_s >= t_gc {
            LandState::GroundContact
        } else {
            LandState::Airborne
        };
        Ok(self.state)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_invalid_config_and_samples() {
        let mut cfg = LandDetectorConfig::default();
        cfg.max_vz_mps = f64::NAN;
        assert!(matches!(
            TouchdownLandDetector::new(cfg),
            Err(LandDetectorError::InvalidConfig(_))
        ));
        let mut det = TouchdownLandDetector::new(LandDetectorConfig::default()).unwrap();
        assert!(matches!(
            det.update(f64::INFINITY, 0.0, 0.1, 0.1),
            Err(LandDetectorError::InvalidSample(_))
        ));
        assert!(matches!(
            det.update(0.0, 0.0, 0.1, 0.0),
            Err(LandDetectorError::InvalidSample(_))
        ));
    }

    #[test]
    fn transitions_through_all_states_and_resets_on_takeoff() {
        let mut det = TouchdownLandDetector::new(LandDetectorConfig::default()).unwrap();
        assert_eq!(det.state(), LandState::Airborne);
        assert_eq!(
            det.update(0.1, 0.1, 0.1, 0.20).unwrap(),
            LandState::Airborne
        );
        assert_eq!(
            det.update(0.1, 0.1, 0.1, 0.10).unwrap(),
            LandState::GroundContact
        );
        assert_eq!(
            det.update(0.1, 0.1, 0.1, 0.50).unwrap(),
            LandState::MaybeLanded
        );
        assert_eq!(det.update(0.1, 0.1, 0.1, 0.80).unwrap(), LandState::Landed);
        assert_eq!(
            det.update(1.0, 0.1, 0.1, 0.10).unwrap(),
            LandState::Airborne
        );
    }
}
