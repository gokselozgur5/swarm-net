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

pub const SEA_LEVEL_DENSITY_KG_M3: f64 = 1.225;
pub const SEA_LEVEL_PRESSURE_PA: f64 = 101_325.0;
pub const SEA_LEVEL_TEMP_K: f64 = 288.15;
pub const LAPSE_RATE_K_PER_M: f64 = 0.0065;
pub const TROPOPAUSE_ALT_M: f64 = 11_000.0;
pub const TROPOPAUSE_TEMP_K: f64 = 216.65;
pub const GAS_CONSTANT_AIR: f64 = 287.05287;
pub const GRAVITY_MPS2: f64 = 9.80665;

pub fn isa_air_density_kg_m3(altitude_m: f64, isa_temp_offset_c: f64) -> Result<f64, PropellerError> {
    if !altitude_m.is_finite() || !isa_temp_offset_c.is_finite()
        || !(-500.0..=20_000.0).contains(&altitude_m)
    {
        return Err(PropellerError::InvalidAltitude);
    }
    let exponent = GRAVITY_MPS2 / (GAS_CONSTANT_AIR * LAPSE_RATE_K_PER_M);
    let (base_temp_k, pressure_pa) = if altitude_m <= TROPOPAUSE_ALT_M {
        let t = SEA_LEVEL_TEMP_K - LAPSE_RATE_K_PER_M * altitude_m;
        (t, SEA_LEVEL_PRESSURE_PA * (t / SEA_LEVEL_TEMP_K).powf(exponent))
    } else {
        let p_trop = SEA_LEVEL_PRESSURE_PA * (TROPOPAUSE_TEMP_K / SEA_LEVEL_TEMP_K).powf(exponent);
        let p = p_trop * (-GRAVITY_MPS2 * (altitude_m - TROPOPAUSE_ALT_M) / (GAS_CONSTANT_AIR * TROPOPAUSE_TEMP_K)).exp();
        (TROPOPAUSE_TEMP_K, p)
    };
    let actual_temp_k = base_temp_k + isa_temp_offset_c;
    if actual_temp_k <= 50.0 {
        return Err(PropellerError::InvalidAltitude);
    }
    Ok(pressure_pa / (GAS_CONSTANT_AIR * actual_temp_k))
}

pub fn density_ratio_sigma(altitude_m: f64, isa_temp_offset_c: f64) -> Result<f64, PropellerError> {
    Ok(isa_air_density_kg_m3(altitude_m, isa_temp_offset_c)? / SEA_LEVEL_DENSITY_KG_M3)
}

pub fn max_available_thrust_n(config: &PropellerConfig, sigma: f64) -> Result<f64, PropellerError> {
    config.validate()?;
    if !sigma.is_finite() || sigma <= 0.0 {
        return Err(PropellerError::InvalidAltitude);
    }
    Ok(config.sea_level_max_thrust_n * sigma)
}
