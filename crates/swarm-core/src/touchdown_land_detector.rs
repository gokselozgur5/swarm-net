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
}
