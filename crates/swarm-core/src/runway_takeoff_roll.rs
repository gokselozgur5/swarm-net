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

const GRAVITY_MPS2: f64 = 9.80665;
const LIFTOFF_STALL_FACTOR: f64 = 1.15;

pub fn compute_takeoff_roll(cfg: &TakeoffConfig) -> Result<TakeoffResult, TakeoffError> {
    cfg.validate()?;
    let weight_n = cfg.mass_kg * GRAVITY_MPS2;
    let v_stall = (2.0 * weight_n / (cfg.air_density_kg_m3 * cfg.wing_area_m2 * cfg.cl_max)).sqrt();
    let liftoff_airspeed_mps = LIFTOFF_STALL_FACTOR * v_stall;
    let ground_speed_mps = (liftoff_airspeed_mps - cfg.headwind_mps).max(0.0);
    let drag_slope_n =
        weight_n * (cfg.rolling_friction * cfg.slope_rad.cos() + cfg.slope_rad.sin());
    let net_accel_mps2 = (cfg.thrust_n - drag_slope_n) / cfg.mass_kg;
    if net_accel_mps2 <= 0.0 {
        return Err(TakeoffError::InsufficientThrust);
    }
    let ground_roll_m = (ground_speed_mps * ground_speed_mps) / (2.0 * net_accel_mps2);
    let margin_m = cfg.runway_length_m - ground_roll_m;
    Ok(TakeoffResult {
        liftoff_airspeed_mps,
        ground_speed_mps,
        net_accel_mps2,
        ground_roll_m,
        margin_m,
        is_safe: margin_m >= 0.0,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn base_cfg() -> TakeoffConfig {
        TakeoffConfig {
            mass_kg: 12.0,
            thrust_n: 45.0,
            wing_area_m2: 0.65,
            cl_max: 1.4,
            air_density_kg_m3: 1.225,
            rolling_friction: 0.03,
            headwind_mps: 0.0,
            slope_rad: 0.0,
            runway_length_m: 120.0,
        }
    }

    #[test]
    fn nominal_takeoff_is_safe() {
        let res = compute_takeoff_roll(&base_cfg()).unwrap();
        assert!(res.is_safe && res.ground_roll_m > 0.0 && res.margin_m > 0.0);
    }

    #[test]
    fn headwind_reduces_ground_roll() {
        let calm = compute_takeoff_roll(&base_cfg()).unwrap();
        let mut windy = base_cfg();
        windy.headwind_mps = 5.0;
        let res = compute_takeoff_roll(&windy).unwrap();
        assert!(res.ground_roll_m < calm.ground_roll_m);
    }

    #[test]
    fn rejects_invalid_and_insufficient_thrust() {
        let mut bad = base_cfg();
        bad.mass_kg = f64::NAN;
        assert_eq!(
            compute_takeoff_roll(&bad),
            Err(TakeoffError::InvalidInput("mass_kg"))
        );
        let mut weak = base_cfg();
        weak.thrust_n = 1.0;
        assert_eq!(
            compute_takeoff_roll(&weak),
            Err(TakeoffError::InsufficientThrust)
        );
    }
}
