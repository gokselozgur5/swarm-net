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
        Ok(Self {
            roll_min_deg,
            roll_max_deg,
            pitch_min_deg,
            pitch_max_deg,
        })
    }
}

fn clamp_axis(value: f64, min_val: f64, max_val: f64) -> (f64, bool) {
    if value < min_val {
        (min_val, true)
    } else if value > max_val {
        (max_val, true)
    } else {
        (value, false)
    }
}

/// Computes compensating gimbal roll/pitch angles for horizon-lock stabilization.
pub fn compute_horizon_lock(
    vehicle_roll_deg: f64,
    vehicle_pitch_deg: f64,
    target_roll_deg: f64,
    target_pitch_deg: f64,
    limits: GimbalLimits,
) -> Result<GimbalCommand, GimbalError> {
    if !vehicle_roll_deg.is_finite()
        || !vehicle_pitch_deg.is_finite()
        || !target_roll_deg.is_finite()
        || !target_pitch_deg.is_finite()
    {
        return Err(GimbalError::NonFiniteInput);
    }
    let raw_roll = target_roll_deg - vehicle_roll_deg;
    let raw_pitch = target_pitch_deg - vehicle_pitch_deg;
    let (roll_deg, roll_saturated) = clamp_axis(raw_roll, limits.roll_min_deg, limits.roll_max_deg);
    let (pitch_deg, pitch_saturated) =
        clamp_axis(raw_pitch, limits.pitch_min_deg, limits.pitch_max_deg);
    Ok(GimbalCommand {
        roll_deg,
        pitch_deg,
        roll_saturated,
        pitch_saturated,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_limits_validation() {
        assert_eq!(
            GimbalLimits::new(f64::NAN, 30.0, -30.0, 30.0),
            Err(GimbalError::NonFiniteInput)
        );
        assert_eq!(
            GimbalLimits::new(-30.0, 30.0, 10.0, 5.0),
            Err(GimbalError::InvalidLimits)
        );
        assert!(GimbalLimits::new(-30.0, 30.0, -45.0, 45.0).is_ok());
    }

    #[test]
    fn test_horizon_lock_nominal() {
        let lim = GimbalLimits::new(-35.0, 35.0, -45.0, 45.0).unwrap();
        let cmd = compute_horizon_lock(12.0, -8.0, 0.0, -10.0, lim).unwrap();
        assert_eq!(cmd.roll_deg, -12.0);
        assert_eq!(cmd.pitch_deg, -2.0);
        assert!(!cmd.roll_saturated);
        assert!(!cmd.pitch_saturated);
    }

    #[test]
    fn test_horizon_lock_saturation_and_nonfinite() {
        let lim = GimbalLimits::new(-30.0, 30.0, -25.0, 25.0).unwrap();
        let cmd = compute_horizon_lock(-40.0, 30.0, 0.0, 0.0, lim).unwrap();
        assert_eq!(cmd.roll_deg, 30.0);
        assert_eq!(cmd.pitch_deg, -25.0);
        assert!(cmd.roll_saturated);
        assert!(cmd.pitch_saturated);
        assert_eq!(
            compute_horizon_lock(f64::INFINITY, 0.0, 0.0, 0.0, lim),
            Err(GimbalError::NonFiniteInput)
        );
    }
}
