#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ServoSlewError {
    NonFiniteInput,
    InvalidBounds,
    NonPositiveRate,
    NonPositiveDt,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ServoSlewConfig {
    pub min_deflection: f64,
    pub max_deflection: f64,
    pub max_pos_rate: f64,
    pub max_neg_rate: f64,
}

impl ServoSlewConfig {
    pub fn validate(&self) -> Result<(), ServoSlewError> {
        let vals = [
            self.min_deflection,
            self.max_deflection,
            self.max_pos_rate,
            self.max_neg_rate,
        ];
        if vals.iter().any(|v| !v.is_finite()) {
            return Err(ServoSlewError::NonFiniteInput);
        }
        if self.min_deflection > self.max_deflection {
            return Err(ServoSlewError::InvalidBounds);
        }
        if self.max_pos_rate <= 0.0 || self.max_neg_rate <= 0.0 {
            return Err(ServoSlewError::NonPositiveRate);
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ServoSlewState {
    pub position: f64,
    pub rate_saturated: bool,
    pub pos_saturated: bool,
    pub sat_duration_s: f64,
}
