//! 3D terrain line-of-sight and Fresnel clearance occlusion checker.

/// A 3D point in local Cartesian coordinates (meters).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Point3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

/// Configuration for terrain LOS and Fresnel zone clearance checks.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TerrainLosConfig {
    pub wavelength_m: f64,
    pub required_fresnel_fraction: f64,
    pub earth_radius_m: f64,
}

impl Default for TerrainLosConfig {
    fn default() -> Self {
        Self {
            wavelength_m: 0.125,
            required_fresnel_fraction: 0.6,
            earth_radius_m: 6_371_000.0 * (4.0 / 3.0),
        }
    }
}

/// Result of a terrain line-of-sight evaluation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TerrainLosResult {
    pub clear: bool,
    pub min_clearance_m: f64,
    pub worst_fresnel_clearance_m: f64,
    pub max_obstruction_m: f64,
    pub worst_fraction: f64,
}

/// Validation errors for terrain LOS inputs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TerrainLosError {
    InvalidInput(&'static str),
    EmptyProfile,
}

pub(crate) fn validate_inputs(
    a: Point3,
    b: Point3,
    profile: &[f64],
    cfg: &TerrainLosConfig,
) -> Result<(), TerrainLosError> {
    if !a.x.is_finite() || !a.y.is_finite() || !a.z.is_finite() {
        return Err(TerrainLosError::InvalidInput("point a must be finite"));
    }
    if !b.x.is_finite() || !b.y.is_finite() || !b.z.is_finite() {
        return Err(TerrainLosError::InvalidInput("point b must be finite"));
    }
    if !cfg.wavelength_m.is_finite() || cfg.wavelength_m <= 0.0 {
        return Err(TerrainLosError::InvalidInput("wavelength_m must be > 0"));
    }
    if !cfg.required_fresnel_fraction.is_finite() || cfg.required_fresnel_fraction < 0.0 {
        return Err(TerrainLosError::InvalidInput("required_fresnel_fraction must be >= 0"));
    }
    if !cfg.earth_radius_m.is_finite() || cfg.earth_radius_m <= 0.0 {
        return Err(TerrainLosError::InvalidInput("earth_radius_m must be > 0"));
    }
    if profile.is_empty() {
        return Err(TerrainLosError::EmptyProfile);
    }
    if profile.iter().any(|h| !h.is_finite()) {
        return Err(TerrainLosError::InvalidInput("profile heights must be finite"));
    }
    Ok(())
}
