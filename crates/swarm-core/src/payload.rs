//! Payload management, mass budget validation, and release state machine.

/// Errors returned by payload operations.
#[derive(Debug, Clone, PartialEq)]
pub enum PayloadError {
    Overweight { mass_kg: f64, max_kg: f64 },
    InvalidState { expected: &'static str, actual: PayloadState },
    InterlockFailed(&'static str),
    InvalidMass(f64),
    NoPayloadLoaded,
}

/// Lifecycle state of the payload release mechanism.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PayloadState {
    Empty,
    Locked,
    Armed,
    Releasing,
    Released,
    Fault,
}

/// Specification of a single cargo/payload item.
#[derive(Debug, Clone, PartialEq)]
pub struct PayloadSpec {
    pub id: u32,
    pub mass_kg: f64,
    pub fragile: bool,
}

/// Safety and capacity configuration for the payload bay.
#[derive(Debug, Clone, PartialEq)]
pub struct PayloadConfig {
    pub max_mass_kg: f64,
    pub min_release_alt_m: f64,
    pub max_release_alt_m: f64,
    pub max_release_speed_mps: f64,
}

impl Default for PayloadConfig {
    fn default() -> Self {
        Self {
            max_mass_kg: 5.0,
            min_release_alt_m: 1.5,
            max_release_alt_m: 50.0,
            max_release_speed_mps: 2.0,
        }
    }
}

/// Controls payload loading, arming, interlock checks, and release.
#[derive(Debug, Clone)]
pub struct PayloadController {
    config: PayloadConfig,
    state: PayloadState,
    current: Option<PayloadSpec>,
}

impl PayloadController {
    pub fn new(config: PayloadConfig) -> Self {
        Self { config, state: PayloadState::Empty, current: None }
    }

    pub fn state(&self) -> PayloadState {
        self.state
    }

    pub fn current_payload(&self) -> Option<&PayloadSpec> {
        self.current.as_ref()
    }

    pub fn load(&mut self, spec: PayloadSpec) -> Result<(), PayloadError> {
        if self.state != PayloadState::Empty && self.state != PayloadState::Released {
            return Err(PayloadError::InvalidState { expected: "Empty or Released", actual: self.state });
        }
        if !spec.mass_kg.is_finite() || spec.mass_kg <= 0.0 {
            return Err(PayloadError::InvalidMass(spec.mass_kg));
        }
        if spec.mass_kg > self.config.max_mass_kg {
            return Err(PayloadError::Overweight { mass_kg: spec.mass_kg, max_kg: self.config.max_mass_kg });
        }
        self.current = Some(spec);
        self.state = PayloadState::Locked;
        Ok(())
    }

    pub fn arm(&mut self) -> Result<(), PayloadError> {
        if self.state != PayloadState::Locked {
            return Err(PayloadError::InvalidState { expected: "Locked", actual: self.state });
        }
        self.state = PayloadState::Armed;
        Ok(())
    }

    pub fn release(&mut self, alt_m: f64, speed_mps: f64) -> Result<(), PayloadError> {
        if self.state != PayloadState::Armed {
            return Err(PayloadError::InvalidState { expected: "Armed", actual: self.state });
        }
        if alt_m < self.config.min_release_alt_m || alt_m > self.config.max_release_alt_m {
            return Err(PayloadError::InterlockFailed("altitude out of release envelope"));
        }
        if speed_mps > self.config.max_release_speed_mps {
            return Err(PayloadError::InterlockFailed("ground speed exceeds release limit"));
        }
        self.state = PayloadState::Releasing;
        Ok(())
    }

    pub fn confirm_released(&mut self) -> Result<PayloadSpec, PayloadError> {
        if self.state != PayloadState::Releasing {
            return Err(PayloadError::InvalidState { expected: "Releasing", actual: self.state });
        }
        self.state = PayloadState::Released;
        self.current.take().ok_or(PayloadError::NoPayloadLoaded)
    }

    pub fn trigger_fault(&mut self) {
        self.state = PayloadState::Fault;
    }
}
