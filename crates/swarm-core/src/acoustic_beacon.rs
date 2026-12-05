//! TDOA acoustic emergency beacon localizer for 2D and 3D swarm arrays.

use crate::vec3::Vec3;

/// Default speed of sound in dry air at 20 C (m/s).
pub const DEFAULT_SPEED_OF_SOUND_MPS: f64 = 343.0;

/// Errors returned by acoustic emergency beacon localization.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AcousticBeaconError {
    InvalidConfig,
    InsufficientReceivers,
    InvalidMeasurement,
    SingularGeometry,
    DidNotConverge,
}

/// Spatial dimensionality used by the iterative TDOA solver.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SolverMode {
    Plan2D,
    Spatial3D,
}

/// Configuration for the damped Gauss-Newton TDOA localizer.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BeaconSolverConfig {
    pub speed_of_sound_mps: f64,
    pub mode: SolverMode,
    pub max_iterations: usize,
    pub convergence_tol_m: f64,
    pub damping: f64,
    pub residual_scale_m: f64,
}

impl Default for BeaconSolverConfig {
    fn default() -> Self {
        Self {
            speed_of_sound_mps: DEFAULT_SPEED_OF_SOUND_MPS,
            mode: SolverMode::Spatial3D,
            max_iterations: 40,
            convergence_tol_m: 1e-4,
            damping: 1e-3,
            residual_scale_m: 1.5,
        }
    }
}

impl BeaconSolverConfig {
    /// Validates speed of sound, iteration cap, and damping bounds.
    pub fn validate(&self) -> Result<(), AcousticBeaconError> {
        let pos = [self.speed_of_sound_mps, self.convergence_tol_m, self.residual_scale_m];
        if self.max_iterations == 0
            || !self.damping.is_finite()
            || self.damping < 0.0
            || pos.iter().any(|v| !v.is_finite() || *v <= 0.0)
        {
            return Err(AcousticBeaconError::InvalidConfig);
        }
        Ok(())
    }
}

/// Acoustic arrival observation recorded at a receiver node.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ReceiverObservation {
    pub receiver_id: u32,
    pub position: Vec3,
    pub arrival_time_s: f64,
    pub snr_db: f64,
}

/// Localized acoustic emergency beacon position and quality metrics.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BeaconEstimate {
    pub position: Vec3,
    pub rms_residual_m: f64,
    pub confidence: f64,
    pub iterations: usize,
    pub converged: bool,
}

/// Computes speed of sound (m/s) from ambient air temperature in Celsius.
pub fn speed_of_sound_from_temp_c(temp_c: f64) -> Result<f64, AcousticBeaconError> {
    if !temp_c.is_finite() || !(-80.0..=80.0).contains(&temp_c) {
        return Err(AcousticBeaconError::InvalidConfig);
    }
    Ok(331.3 + 0.606 * temp_c)
}
