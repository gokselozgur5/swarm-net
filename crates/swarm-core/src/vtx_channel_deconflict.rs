//! 5.8 GHz FPV VTX channel deconfliction with IMD3 avoidance.

/// Configuration for 5.8 GHz VTX channel deconfliction.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VtxDeconflictConfig {
    /// Minimum center-frequency spacing between any two channels (MHz).
    pub min_spacing_mhz: f64,
    /// Minimum guard from any third-order intermodulation (IMD3) product (MHz).
    pub imd3_guard_mhz: f64,
}

impl Default for VtxDeconflictConfig {
    fn default() -> Self {
        Self {
            min_spacing_mhz: 35.0,
            imd3_guard_mhz: 20.0,
        }
    }
}

/// Errors returned by VTX channel deconfliction.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum VtxDeconflictError {
    /// Candidate channel band is empty.
    EmptyBand,
    /// Minimum spacing or IMD3 guard is not positive and finite.
    InvalidSpacing,
    /// Candidate frequencies contain non-finite or non-positive values.
    InvalidFrequency,
    /// Fewer conflict-free channels exist than requested UAVs.
    InsufficientChannels { requested: usize, available: usize },
}

/// Validate deconfliction configuration and candidate channel frequencies.
pub fn validate_inputs(
    candidates_mhz: &[f64],
    config: VtxDeconflictConfig,
) -> Result<(), VtxDeconflictError> {
    if candidates_mhz.is_empty() {
        return Err(VtxDeconflictError::EmptyBand);
    }
    if !config.min_spacing_mhz.is_finite()
        || config.min_spacing_mhz <= 0.0
        || !config.imd3_guard_mhz.is_finite()
        || config.imd3_guard_mhz <= 0.0
    {
        return Err(VtxDeconflictError::InvalidSpacing);
    }
    if candidates_mhz.iter().any(|&f| !f.is_finite() || f <= 0.0) {
        return Err(VtxDeconflictError::InvalidFrequency);
    }
    Ok(())
}
