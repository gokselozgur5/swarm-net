//! RF-silent optical strobe ID decoder and bearing triangulation localizer.

/// Optical spectrum band used by the beacon emitter.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OpticalBand {
    Infrared850nm,
    Infrared940nm,
    VisibleRed,
    VisibleGreen,
}

/// Errors returned by optical strobe decoding and bearing triangulation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OpticalBeaconError {
    InvalidConfig,
    InvalidStrobeSequence,
    PreambleMismatch,
    ChecksumMismatch,
    InsufficientBearings,
    InvalidBearing,
    SingularGeometry,
}

/// Configuration for optical strobe pulse decoding and encoding.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StrobeConfig {
    pub slot_duration_ms: f64,
    pub tolerance_ratio: f64,
    pub min_contrast: f64,
    pub preamble: u8,
}

impl Default for StrobeConfig {
    fn default() -> Self {
        Self { slot_duration_ms: 10.0, tolerance_ratio: 0.25, min_contrast: 0.35, preamble: 0xA }
    }
}

impl StrobeConfig {
    /// Validates timing, tolerance, contrast, and 4-bit preamble bounds.
    pub fn validate(&self) -> Result<(), OpticalBeaconError> {
        let valid_slot = self.slot_duration_ms.is_finite() && self.slot_duration_ms > 0.0;
        let valid_tol = self.tolerance_ratio.is_finite() && (0.0..=0.45).contains(&self.tolerance_ratio);
        let valid_con = self.min_contrast.is_finite() && (0.0..=1.0).contains(&self.min_contrast);
        if !valid_slot || !valid_tol || !valid_con || self.preamble > 0x0F {
            return Err(OpticalBeaconError::InvalidConfig);
        }
        Ok(())
    }
}
