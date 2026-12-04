//! Acoustic Time-Difference-of-Arrival (TDOA) bearing and localization.

use crate::vec3::Vec3;

/// Default speed of sound in dry air at 20 C (m/s).
pub const DEFAULT_SPEED_OF_SOUND: f64 = 343.0;

/// Errors returned by acoustic localization operations.
#[derive(Debug, Clone, PartialEq)]
pub enum AcousticError {
    InsufficientMics,
    InvalidSpeedOfSound,
    SingularGeometry,
}

/// Configuration for acoustic array processing.
#[derive(Debug, Clone, Copy)]
pub struct AcousticConfig {
    pub speed_of_sound: f64,
    pub min_snr_db: f64,
}

impl Default for AcousticConfig {
    fn default() -> Self {
        Self {
            speed_of_sound: DEFAULT_SPEED_OF_SOUND,
            min_snr_db: 6.0,
        }
    }
}

/// A 3D microphone array used for TDOA bearing estimation.
#[derive(Debug, Clone)]
pub struct MicArray {
    pub positions: Vec<Vec3>,
    pub config: AcousticConfig,
}
