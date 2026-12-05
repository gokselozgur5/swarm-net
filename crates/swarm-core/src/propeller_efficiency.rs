//! Altitude density-corrected propeller thrust, power, and endurance estimator.

#[derive(Debug, Clone, PartialEq)]
pub enum PropellerError {
    InvalidMass,
    InvalidRotorCount,
    InvalidDiskArea,
    InvalidEfficiency,
    InvalidPowerLimit,
    InvalidBatteryEnergy,
    InvalidDragArea,
    InvalidSpeed,
    InvalidAltitude,
    InsufficientThrust,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PropellerConfig {
    pub mass_kg: f64,
    pub rotor_count: usize,
    pub disk_area_per_rotor_m2: f64,
    pub figure_of_merit: f64,
    pub propulsive_efficiency: f64,
    pub max_shaft_power_w: f64,
    pub sea_level_max_thrust_n: f64,
    pub equivalent_flat_plate_area_m2: f64,
    pub avionics_power_w: f64,
    pub usable_battery_wh: f64,
}

impl PropellerConfig {
    pub fn validate(&self) -> Result<(), PropellerError> {
        let pos = |v: f64| v.is_finite() && v > 0.0;
        let nonneg = |v: f64| v.is_finite() && v >= 0.0;
        let unit = |v: f64| pos(v) && v <= 1.0;
        if !pos(self.mass_kg) { return Err(PropellerError::InvalidMass); }
        if self.rotor_count == 0 { return Err(PropellerError::InvalidRotorCount); }
        if !pos(self.disk_area_per_rotor_m2) { return Err(PropellerError::InvalidDiskArea); }
        if !unit(self.figure_of_merit) || !unit(self.propulsive_efficiency) { return Err(PropellerError::InvalidEfficiency); }
        if !pos(self.max_shaft_power_w) || !pos(self.sea_level_max_thrust_n) || !nonneg(self.avionics_power_w) { return Err(PropellerError::InvalidPowerLimit); }
        if !pos(self.usable_battery_wh) { return Err(PropellerError::InvalidBatteryEnergy); }
        if !nonneg(self.equivalent_flat_plate_area_m2) { return Err(PropellerError::InvalidDragArea); }
        Ok(())
    }
}
