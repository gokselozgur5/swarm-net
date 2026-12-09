/// Configuration for 1D Cell-Averaging CFAR detector.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CfarConfig {
    pub guard_cells: usize,
    pub training_cells: usize,
    pub pfa: f64,
}

/// Detected target above the adaptive CFAR threshold.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CfarDetection {
    pub index: usize,
    pub signal: f64,
    pub threshold: f64,
}

/// Validation errors for CA-CFAR inputs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CfarError {
    ZeroTrainingCells,
    InvalidPfa,
    NonFiniteInput,
}

/// Compute CA-CFAR threshold multiplier alpha = N * (P_fa^(-1/N) - 1).
pub fn alpha_factor(num_training_cells: usize, pfa: f64) -> f64 {
    let n = num_training_cells as f64;
    n * (pfa.powf(-1.0 / n) - 1.0)
}

/// Validate CFAR configuration and finite signal samples.
pub fn validate_inputs(signal: &[f64], config: &CfarConfig) -> Result<(), CfarError> {
    if config.training_cells == 0 {
        return Err(CfarError::ZeroTrainingCells);
    }
    if !config.pfa.is_finite() || config.pfa <= 0.0 || config.pfa >= 1.0 {
        return Err(CfarError::InvalidPfa);
    }
    if signal.iter().any(|v| !v.is_finite() || *v < 0.0) {
        return Err(CfarError::NonFiniteInput);
    }
    Ok(())
}
