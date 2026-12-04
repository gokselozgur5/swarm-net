//! Aerodynamic drag force, dynamic pressure, and terminal velocity primitives.

#[derive(Debug, Clone, PartialEq)]
pub enum AeroDragError {
    InvalidAirDensity,
    InvalidDragCoefficient,
    InvalidArea,
    InvalidMass,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AeroDragConfig {
    pub air_density_kg_m3: f64,
    pub drag_coefficient: f64,
    pub reference_area_m2: f64,
    pub mass_kg: f64,
}

impl AeroDragConfig {
    pub fn validate(&self) -> Result<(), AeroDragError> {
        if self.air_density_kg_m3 < 0.0 || !self.air_density_kg_m3.is_finite() {
            return Err(AeroDragError::InvalidAirDensity);
        }
        if self.drag_coefficient < 0.0 || !self.drag_coefficient.is_finite() {
            return Err(AeroDragError::InvalidDragCoefficient);
        }
        if self.reference_area_m2 <= 0.0 || !self.reference_area_m2.is_finite() {
            return Err(AeroDragError::InvalidArea);
        }
        if self.mass_kg <= 0.0 || !self.mass_kg.is_finite() {
            return Err(AeroDragError::InvalidMass);
        }
        Ok(())
    }
}

pub fn dynamic_pressure_pa(air_density_kg_m3: f64, speed_mps: f64) -> f64 {
    0.5 * air_density_kg_m3 * speed_mps * speed_mps
}

pub fn drag_force_n(config: &AeroDragConfig, velocity_mps: [f64; 3]) -> Result<[f64; 3], AeroDragError> {
    config.validate()?;
    let speed = (velocity_mps[0].powi(2) + velocity_mps[1].powi(2) + velocity_mps[2].powi(2)).sqrt();
    if speed == 0.0 {
        return Ok([0.0, 0.0, 0.0]);
    }
    let scale = -0.5 * config.air_density_kg_m3 * config.drag_coefficient * config.reference_area_m2 * speed;
    Ok([velocity_mps[0] * scale, velocity_mps[1] * scale, velocity_mps[2] * scale])
}

pub fn terminal_velocity_mps(config: &AeroDragConfig, gravity_mps2: f64) -> Result<f64, AeroDragError> {
    config.validate()?;
    let denom = config.air_density_kg_m3 * config.drag_coefficient * config.reference_area_m2;
    if denom <= 0.0 || gravity_mps2 <= 0.0 {
        return Ok(f64::INFINITY);
    }
    Ok(((2.0 * config.mass_kg * gravity_mps2) / denom).sqrt())
}
