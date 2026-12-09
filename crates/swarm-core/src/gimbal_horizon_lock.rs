//! Two-axis roll/pitch camera gimbal horizon-lock stabilizer.

/// Mechanical travel limits for roll and pitch axes in degrees.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GimbalLimits {
    pub roll_min_deg: f64,
    pub roll_max_deg: f64,
    pub pitch_min_deg: f64,
    pub pitch_max_deg: f64,
}

/// Output gimbal command with per-axis saturation indicators.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GimbalCommand {
    pub roll_deg: f64,
    pub pitch_deg: f64,
    pub roll_saturated: bool,
    pub pitch_saturated: bool,
}

/// Validation errors for gimbal configuration and attitude inputs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GimbalError {
    NonFiniteInput,
    InvalidLimits,
}

impl GimbalLimits {
    /// Creates validated mechanical travel limits in degrees.
    pub fn new(
        roll_min_deg: f64,
        roll_max_deg: f64,
        pitch_min_deg: f64,
        pitch_max_deg: f64,
    ) -> Result<Self, GimbalError> {
        if !roll_min_deg.is_finite()
            || !roll_max_deg.is_finite()
            || !pitch_min_deg.is_finite()
            || !pitch_max_deg.is_finite()
        {
            return Err(GimbalError::NonFiniteInput);
        }
        if roll_min_deg > roll_max_deg || pitch_min_deg > pitch_max_deg {
            return Err(GimbalError::InvalidLimits);
        }
        Ok(Self { roll_min_deg, roll_max_deg, pitch_min_deg, pitch_max_deg })
    }
}
