//! Three-phase Return-to-Launch (RTL) climb, cruise, and descent planner.

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RtlPhase {
    Climb,
    CruiseHome,
    Descend,
    Landed,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RtlConfig {
    pub rtl_alt_m: f64,
    pub terrain_floor_m: f64,
    pub climb_rate_mps: f64,
    pub cruise_speed_mps: f64,
    pub descent_rate_mps: f64,
    pub arrival_radius_m: f64,
    pub landing_alt_m: f64,
}

impl RtlConfig {
    pub fn validate(&self) -> Result<(), &'static str> {
        let finite = [
            self.rtl_alt_m,
            self.terrain_floor_m,
            self.climb_rate_mps,
            self.cruise_speed_mps,
            self.descent_rate_mps,
            self.arrival_radius_m,
            self.landing_alt_m,
        ];
        if finite.iter().any(|v| !v.is_finite()) {
            return Err("all RTL config parameters must be finite");
        }
        if self.climb_rate_mps <= 0.0 || self.cruise_speed_mps <= 0.0 || self.descent_rate_mps <= 0.0
        {
            return Err("climb, cruise, and descent speeds must be positive");
        }
        if self.terrain_floor_m < 0.0 || self.arrival_radius_m <= 0.0 {
            return Err("terrain floor must be non-negative and arrival radius positive");
        }
        Ok(())
    }

    pub fn safe_cruise_alt(&self) -> f64 {
        self.rtl_alt_m.max(self.terrain_floor_m)
    }
}
