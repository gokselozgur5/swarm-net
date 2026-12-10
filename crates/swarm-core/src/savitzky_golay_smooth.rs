/// Supported Savitzky-Golay window lengths (quadratic polynomial).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SavgolWindow {
    Five = 5,
    Seven = 7,
}

impl SavgolWindow {
    /// Converts a raw window size into a supported `SavgolWindow`.
    pub fn from_usize(size: usize) -> Result<Self, SavgolError> {
        match size {
            5 => Ok(Self::Five),
            7 => Ok(Self::Seven),
            other => Err(SavgolError::InvalidWindowSize(other)),
        }
    }
}

/// Errors returned by Savitzky-Golay smoothing and differentiation.
#[derive(Debug, Clone, PartialEq)]
pub enum SavgolError {
    InvalidWindowSize(usize),
    NonPositiveDt(f64),
    NonFiniteInput,
}

/// Smoothed signal and first-derivative estimate from Savitzky-Golay FIR filtering.
#[derive(Debug, Clone, PartialEq)]
pub struct SavgolResult {
    pub smoothed: Vec<f64>,
    pub derivative: Vec<f64>,
}

/// Validates input samples and sample interval `dt` before filtering.
pub fn validate_savgol_inputs(samples: &[f64], dt: f64) -> Result<(), SavgolError> {
    if !dt.is_finite() || dt <= 0.0 {
        return Err(SavgolError::NonPositiveDt(dt));
    }
    if samples.iter().any(|v| !v.is_finite()) {
        return Err(SavgolError::NonFiniteInput);
    }
    Ok(())
}
