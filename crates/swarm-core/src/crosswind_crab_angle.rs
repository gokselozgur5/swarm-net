#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CrabAngleError {
    InvalidAirspeed,
    NonFiniteInput,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CrabAngleResult {
    pub heading_rad: f64,
    pub crab_angle_rad: f64,
    pub ground_speed_mps: f64,
    pub clamped: bool,
}

pub(crate) fn validate_inputs(
    desired_course_rad: f64,
    airspeed_mps: f64,
    wind_speed_mps: f64,
    wind_dir_rad: f64,
) -> Result<(), CrabAngleError> {
    if !desired_course_rad.is_finite()
        || !airspeed_mps.is_finite()
        || !wind_speed_mps.is_finite()
        || !wind_dir_rad.is_finite()
    {
        return Err(CrabAngleError::NonFiniteInput);
    }
    if airspeed_mps <= 0.0 || wind_speed_mps < 0.0 {
        return Err(CrabAngleError::InvalidAirspeed);
    }
    Ok(())
}
