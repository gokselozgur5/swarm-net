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
        return Err(TerrainLosError::InvalidInput(
            "required_fresnel_fraction must be >= 0",
        ));
    }
    if !cfg.earth_radius_m.is_finite() || cfg.earth_radius_m <= 0.0 {
        return Err(TerrainLosError::InvalidInput("earth_radius_m must be > 0"));
    }
    if profile.is_empty() {
        return Err(TerrainLosError::EmptyProfile);
    }
    if profile.iter().any(|h| !h.is_finite()) {
        return Err(TerrainLosError::InvalidInput(
            "profile heights must be finite",
        ));
    }
    Ok(())
}

/// Evaluate 3D line-of-sight and Fresnel clearance between `a` and `b` over `profile`.
pub fn check_terrain_los(
    a: Point3,
    b: Point3,
    profile: &[f64],
    cfg: &TerrainLosConfig,
) -> Result<TerrainLosResult, TerrainLosError> {
    validate_inputs(a, b, profile, cfg)?;
    let horiz_dist = (b.x - a.x).hypot(b.y - a.y);
    if horiz_dist == 0.0 {
        let terrain_max = profile.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        let clearance = a.z.min(b.z) - terrain_max;
        return Ok(TerrainLosResult {
            clear: clearance >= 0.0,
            min_clearance_m: clearance,
            worst_fresnel_clearance_m: clearance,
            max_obstruction_m: (-clearance).max(0.0),
            worst_fraction: 0.0,
        });
    }

    let n = profile.len();
    let mut min_clearance = f64::INFINITY;
    let mut worst_fresnel = f64::INFINITY;
    let mut worst_frac = 0.0;

    for (i, &h) in profile.iter().enumerate() {
        let frac = if n == 1 {
            0.5
        } else {
            i as f64 / (n - 1) as f64
        };
        let d1 = frac * horiz_dist;
        let d2 = horiz_dist - d1;
        let bulge = (d1 * d2) / (2.0 * cfg.earth_radius_m);
        let los_z = a.z + frac * (b.z - a.z);
        let clearance = los_z - (h + bulge);
        let fresnel_r = ((cfg.wavelength_m * d1 * d2) / horiz_dist).sqrt();
        let fresnel_clearance = clearance - cfg.required_fresnel_fraction * fresnel_r;

        if clearance < min_clearance {
            min_clearance = clearance;
        }
        if fresnel_clearance < worst_fresnel {
            worst_fresnel = fresnel_clearance;
            worst_frac = frac;
        }
    }

    Ok(TerrainLosResult {
        clear: worst_fresnel >= 0.0,
        min_clearance_m: min_clearance,
        worst_fresnel_clearance_m: worst_fresnel,
        max_obstruction_m: (-min_clearance).max(0.0),
        worst_fraction: worst_frac,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn clear_flat_terrain() {
        let a = Point3 {
            x: 0.0,
            y: 0.0,
            z: 50.0,
        };
        let b = Point3 {
            x: 1000.0,
            y: 0.0,
            z: 50.0,
        };
        let res = check_terrain_los(a, b, &[0.0, 0.0, 0.0], &TerrainLosConfig::default()).unwrap();
        assert!(res.clear);
        assert!(res.min_clearance_m > 49.0);
        assert_eq!(res.max_obstruction_m, 0.0);
    }

    #[test]
    fn occluded_by_ridge() {
        let a = Point3 {
            x: 0.0,
            y: 0.0,
            z: 50.0,
        };
        let b = Point3 {
            x: 1000.0,
            y: 0.0,
            z: 50.0,
        };
        let res = check_terrain_los(a, b, &[0.0, 70.0, 0.0], &TerrainLosConfig::default()).unwrap();
        assert!(!res.clear);
        assert!(res.max_obstruction_m >= 20.0);
        assert!((res.worst_fraction - 0.5).abs() < 1e-9);
    }

    #[test]
    fn fresnel_zone_violation() {
        let a = Point3 {
            x: 0.0,
            y: 0.0,
            z: 50.0,
        };
        let b = Point3 {
            x: 1000.0,
            y: 0.0,
            z: 50.0,
        };
        let res = check_terrain_los(a, b, &[0.0, 49.0, 0.0], &TerrainLosConfig::default()).unwrap();
        assert!(!res.clear);
        assert!(res.min_clearance_m > 0.0);
        assert!(res.worst_fresnel_clearance_m < 0.0);
    }

    #[test]
    fn coincident_horizontal_points() {
        let a = Point3 {
            x: 10.0,
            y: 20.0,
            z: 30.0,
        };
        let b = Point3 {
            x: 10.0,
            y: 20.0,
            z: 25.0,
        };
        let res = check_terrain_los(a, b, &[10.0, 20.0], &TerrainLosConfig::default()).unwrap();
        assert!(res.clear);
        assert!((res.min_clearance_m - 5.0).abs() < 1e-9);
    }

    #[test]
    fn rejects_invalid_inputs() {
        let a = Point3 {
            x: f64::NAN,
            y: 0.0,
            z: 10.0,
        };
        let b = Point3 {
            x: 10.0,
            y: 0.0,
            z: 10.0,
        };
        let cfg = TerrainLosConfig::default();
        assert!(matches!(
            check_terrain_los(a, b, &[0.0], &cfg),
            Err(TerrainLosError::InvalidInput(_))
        ));
        let a_ok = Point3 {
            x: 0.0,
            y: 0.0,
            z: 10.0,
        };
        assert_eq!(
            check_terrain_los(a_ok, b, &[], &cfg),
            Err(TerrainLosError::EmptyProfile)
        );
    }
}
