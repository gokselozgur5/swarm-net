//! Fixed-wing UAV takeoff ground-roll and runway sufficiency calculator.

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TakeoffConfig {
    pub mass_kg: f64,
    pub thrust_n: f64,
    pub wing_area_m2: f64,
    pub cl_max: f64,
    pub air_density_kg_m3: f64,
    pub rolling_friction: f64,
    pub headwind_mps: f64,
    pub slope_rad: f64,
    pub runway_length_m: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TakeoffResult {
    pub liftoff_airspeed_mps: f64,
    pub ground_speed_mps: f64,
    pub net_accel_mps2: f64,
    pub ground_roll_m: f64,
    pub margin_m: f64,
    pub is_safe: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TakeoffError {
    InvalidInput(&'static str),
    InsufficientThrust,
}

impl TakeoffConfig {
    pub fn validate(&self) -> Result<(), TakeoffError> {
        let pos = [
            (self.mass_kg, "mass_kg"),
            (self.thrust_n, "thrust_n"),
            (self.wing_area_m2, "wing_area_m2"),
            (self.cl_max, "cl_max"),
            (self.air_density_kg_m3, "air_density_kg_m3"),
            (self.runway_length_m, "runway_length_m"),
        ];
        for (v, name) in pos {
            if !v.is_finite() || v <= 0.0 {
                return Err(TakeoffError::InvalidInput(name));
            }
        }
        if !self.rolling_friction.is_finite() || self.rolling_friction < 0.0 {
            return Err(TakeoffError::InvalidInput("rolling_friction"));
        }
        if !self.headwind_mps.is_finite() || !self.slope_rad.is_finite() {
            return Err(TakeoffError::InvalidInput("wind_or_slope"));
        }
        Ok(())
    }
}
