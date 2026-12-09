//! Time-optimal 1D trapezoidal/triangular velocity profile generator.

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrapezoidConfig {
    pub v_max: f64,
    pub a_max: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TrapezoidError {
    InvalidDistance,
    InvalidMaxVelocity,
    InvalidMaxAcceleration,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrapezoidState {
    pub pos: f64,
    pub vel: f64,
    pub acc: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrapezoidProfile {
    pub distance: f64,
    pub sign: f64,
    pub v_peak: f64,
    pub a_max: f64,
    pub t_acc: f64,
    pub t_cruise: f64,
    pub t_total: f64,
}

pub fn validate_inputs(distance: f64, config: TrapezoidConfig) -> Result<(), TrapezoidError> {
    if !distance.is_finite() {
        return Err(TrapezoidError::InvalidDistance);
    }
    if !config.v_max.is_finite() || config.v_max <= 0.0 {
        return Err(TrapezoidError::InvalidMaxVelocity);
    }
    if !config.a_max.is_finite() || config.a_max <= 0.0 {
        return Err(TrapezoidError::InvalidMaxAcceleration);
    }
    Ok(())
}
