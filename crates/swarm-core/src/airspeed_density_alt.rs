//! ISA density altitude and indicated-to-true airspeed.

pub const T0_K: f64 = 288.15;
pub const P0_PA: f64 = 101325.0;
pub const LAPSE_K_PER_M: f64 = 0.0065;
pub const G_MPS2: f64 = 9.80665;
pub const R_AIR: f64 = 287.05287;

pub fn rho0() -> f64 {
    P0_PA / (R_AIR * T0_K)
}

/// Static pressure, temperature, and indicated airspeed.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct IsaAirInput {
    pub pressure_pa: f64,
    pub temperature_k: f64,
    pub indicated_airspeed_mps: f64,
}

/// Density, density altitude, and true airspeed.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct IsaAirOutput {
    pub density_kg_m3: f64,
    pub density_altitude_m: f64,
    pub true_airspeed_mps: f64,
}

pub(crate) fn guard_isa_air_input(input: &IsaAirInput) -> Result<(), String> {
    if !input.pressure_pa.is_finite() || input.pressure_pa <= 0.0 {
        return Err("pressure_pa must be finite and > 0".to_string());
    }
    if !input.temperature_k.is_finite() || input.temperature_k <= 0.0 {
        return Err("temperature_k must be finite and > 0".to_string());
    }
    if !input.indicated_airspeed_mps.is_finite() || input.indicated_airspeed_mps < 0.0 {
        return Err("indicated_airspeed_mps must be finite and >= 0".to_string());
    }
    Ok(())
}

pub fn isa_air(input: &IsaAirInput) -> Result<IsaAirOutput, String> {
    guard_isa_air_input(input)?;
    let density = input.pressure_pa / (R_AIR * input.temperature_k);
    let density_altitude_m =
        (T0_K / LAPSE_K_PER_M) * (1.0 - (density / rho0()).powf((LAPSE_K_PER_M * R_AIR) / G_MPS2));
    let true_airspeed_mps = input.indicated_airspeed_mps * (rho0() / density).sqrt();
    Ok(IsaAirOutput {
        density_kg_m3: density,
        density_altitude_m,
        true_airspeed_mps,
    })
}
