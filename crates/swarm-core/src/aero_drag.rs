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

pub fn drag_force_n(
    config: &AeroDragConfig,
    velocity_mps: [f64; 3],
) -> Result<[f64; 3], AeroDragError> {
    config.validate()?;
    let speed =
        (velocity_mps[0].powi(2) + velocity_mps[1].powi(2) + velocity_mps[2].powi(2)).sqrt();
    if speed == 0.0 {
        return Ok([0.0, 0.0, 0.0]);
    }
    let scale = -0.5
        * config.air_density_kg_m3
        * config.drag_coefficient
        * config.reference_area_m2
        * speed;
    Ok([
        velocity_mps[0] * scale,
        velocity_mps[1] * scale,
        velocity_mps[2] * scale,
    ])
}

pub fn terminal_velocity_mps(
    config: &AeroDragConfig,
    gravity_mps2: f64,
) -> Result<f64, AeroDragError> {
    config.validate()?;
    let denom = config.air_density_kg_m3 * config.drag_coefficient * config.reference_area_m2;
    if gravity_mps2 <= 0.0 {
        return Ok(0.0);
    }
    if denom <= 0.0 {
        return Ok(f64::INFINITY);
    }
    Ok(((2.0 * config.mass_kg * gravity_mps2) / denom).sqrt())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_config() -> AeroDragConfig {
        AeroDragConfig {
            air_density_kg_m3: 1.225,
            drag_coefficient: 0.47,
            reference_area_m2: 0.1,
            mass_kg: 2.0,
        }
    }

    #[test]
    fn dynamic_pressure_matches_half_rho_v_squared() {
        let q = dynamic_pressure_pa(1.225, 10.0);
        assert!((q - 61.25).abs() < 1e-9);
    }

    #[test]
    fn drag_force_opposes_velocity_and_zero_at_rest() {
        let cfg = sample_config();
        assert_eq!(
            drag_force_n(&cfg, [0.0, 0.0, 0.0]).unwrap(),
            [0.0, 0.0, 0.0]
        );
        let f = drag_force_n(&cfg, [10.0, 0.0, 0.0]).unwrap();
        assert!((f[0] + 2.87875).abs() < 1e-6);
        assert_eq!(f[1], 0.0);
        assert_eq!(f[2], 0.0);
    }

    #[test]
    fn terminal_velocity_and_validation_work() {
        let cfg = sample_config();
        let vt = terminal_velocity_mps(&cfg, 9.81).unwrap();
        assert!((vt - 26.106_432).abs() < 1e-5);
        let bad = AeroDragConfig {
            mass_kg: 0.0,
            ..cfg
        };
        assert_eq!(bad.validate(), Err(AeroDragError::InvalidMass));
    }

    #[test]
    fn terminal_velocity_is_zero_when_gravity_is_non_positive() {
        let cfg = sample_config();
        assert_eq!(terminal_velocity_mps(&cfg, 0.0).unwrap(), 0.0);
        assert_eq!(terminal_velocity_mps(&cfg, -9.81).unwrap(), 0.0);
    }
}
