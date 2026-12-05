//! TDOA acoustic emergency beacon localizer for 2D and 3D swarm arrays.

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
