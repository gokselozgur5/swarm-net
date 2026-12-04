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

impl MicArray {
    /// Creates a new microphone array after validating geometry and sound speed.
    pub fn new(positions: Vec<Vec3>, config: AcousticConfig) -> Result<Self, AcousticError> {
        if positions.len() < 3 {
            return Err(AcousticError::InsufficientMics);
        }
        if !config.speed_of_sound.is_finite() || config.speed_of_sound <= 0.0 {
            return Err(AcousticError::InvalidSpeedOfSound);
        }
        Ok(Self { positions, config })
    }

    /// Computes expected TDOA (seconds) between mic `i` and mic `j` for a source at `src`.
    pub fn expected_tdoa(&self, i: usize, j: usize, src: Vec3) -> f64 {
        let di = self.positions[i].distance(src);
        let dj = self.positions[j].distance(src);
        (di - dj) / self.config.speed_of_sound
    }

    /// Estimates a unit bearing vector from arrival times at each microphone.
    pub fn estimate_bearing(&self, arrival_times: &[f64]) -> Result<Vec3, AcousticError> {
        if arrival_times.len() != self.positions.len() {
            return Err(AcousticError::InsufficientMics);
        }
        let mut dir = Vec3::new(0.0, 0.0, 0.0);
        for i in 0..self.positions.len() {
            for j in (i + 1)..self.positions.len() {
                let delta = self.positions[j] - self.positions[i];
                let norm = delta.length();
                if norm > 1e-9 {
                    let dt = arrival_times[i] - arrival_times[j];
                    let weight = (dt * self.config.speed_of_sound) / norm;
                    dir = dir + delta * (weight / norm);
                }
            }
        }
        let len = dir.length();
        if len < 1e-9 {
            return Err(AcousticError::SingularGeometry);
        }
        Ok(dir * (1.0 / len))
    }
}
