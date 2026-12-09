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

fn wrap_pi(angle: f64) -> f64 {
    let mut a = (angle + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU);
    if a < 0.0 {
        a += std::f64::consts::TAU;
    }
    a - std::f64::consts::PI
}

/// Computes heading, crab angle, and ground speed for a desired course under wind.
pub fn compute_crab_angle(
    desired_course_rad: f64,
    airspeed_mps: f64,
    wind_speed_mps: f64,
    wind_dir_rad: f64,
) -> Result<CrabAngleResult, CrabAngleError> {
    validate_inputs(desired_course_rad, airspeed_mps, wind_speed_mps, wind_dir_rad)?;
    let rel_wind = wind_dir_rad - desired_course_rad;
    let v_cross = wind_speed_mps * rel_wind.sin();
    let v_tail = wind_speed_mps * rel_wind.cos();
    let raw_sin = -v_cross / airspeed_mps;
    let clamped = raw_sin.abs() > 1.0;
    let sin_crab = raw_sin.clamp(-1.0, 1.0);
    let crab_angle_rad = sin_crab.asin();
    let heading_rad = wrap_pi(desired_course_rad + crab_angle_rad);
    let ground_speed_mps = (airspeed_mps * crab_angle_rad.cos() + v_tail).max(0.0);
    Ok(CrabAngleResult {
        heading_rad,
        crab_angle_rad,
        ground_speed_mps,
        clamped,
    })
}
