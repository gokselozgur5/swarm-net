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

/// Converts arrival time difference `(arrival_i_s - arrival_j_s)` to range difference (m).
pub fn tdoa_range_difference_m(
    arrival_i_s: f64,
    arrival_j_s: f64,
    speed_of_sound_mps: f64,
) -> Result<f64, AcousticBeaconError> {
    if !arrival_i_s.is_finite() || !arrival_j_s.is_finite() {
        return Err(AcousticBeaconError::InvalidMeasurement);
    }
    if !speed_of_sound_mps.is_finite() || speed_of_sound_mps <= 0.0 {
        return Err(AcousticBeaconError::InvalidConfig);
    }
    Ok((arrival_i_s - arrival_j_s) * speed_of_sound_mps)
}

/// Computes Euclidean range difference `||source - receiver_i|| - ||source - receiver_ref||`.
pub fn expected_range_difference_m(source: Vec3, receiver_i: Vec3, receiver_ref: Vec3) -> f64 {
    source.sub(receiver_i).norm() - source.sub(receiver_ref).norm()
}

/// Computes normalized localization confidence in `[0.0, 1.0]` from RMS residual and array size.
pub fn compute_residual_confidence(
    rms_residual_m: f64,
    receiver_count: usize,
    min_required: usize,
    converged: bool,
    residual_scale_m: f64,
) -> f64 {
    if !rms_residual_m.is_finite() || !residual_scale_m.is_finite() || residual_scale_m <= 0.0 {
        return 0.0;
    }
    let res_score = (-rms_residual_m.max(0.0) / residual_scale_m).exp();
    let geom_factor = (receiver_count as f64 / (min_required + 1).max(1) as f64).clamp(0.4, 1.0);
    let conv_factor = if converged { 1.0 } else { 0.5 };
    (res_score * geom_factor * conv_factor).clamp(0.0, 1.0)
}
