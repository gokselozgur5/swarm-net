//! Terrain-following navigation primitives using DEM elevation grids.

/// Errors returned by terrain-following navigation operations.
#[derive(Debug, Clone, PartialEq)]
pub enum TerrainNavError {
    InvalidGridDimensions,
    DataLengthMismatch,
    NonPositiveResolution,
    OutOfBounds,
    InvalidConfig,
}

/// Configuration for terrain-following altitude and climb guidance.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TerrainNavConfig {
    pub target_agl_m: f64,
    pub min_agl_m: f64,
    pub max_climb_rate_mps: f64,
    pub gain: f64,
}

/// Regular 2D Digital Elevation Model (DEM) grid in local ENU coordinates.
#[derive(Debug, Clone, PartialEq)]
pub struct DemGrid {
    pub cols: usize,
    pub rows: usize,
    pub resolution_m: f64,
    pub elevations_m: Vec<f64>,
}

impl DemGrid {
    /// Creates a new DEM grid after validating dimensions and resolution.
    pub fn new(
        cols: usize,
        rows: usize,
        resolution_m: f64,
        elevations_m: Vec<f64>,
    ) -> Result<Self, TerrainNavError> {
        if cols < 2 || rows < 2 {
            return Err(TerrainNavError::InvalidGridDimensions);
        }
        if resolution_m <= 0.0 || !resolution_m.is_finite() {
            return Err(TerrainNavError::NonPositiveResolution);
        }
        let expected_len = cols
            .checked_mul(rows)
            .ok_or(TerrainNavError::InvalidGridDimensions)?;
        if elevations_m.len() != expected_len {
            return Err(TerrainNavError::DataLengthMismatch);
        }
        if elevations_m.iter().any(|e| !e.is_finite()) {
            return Err(TerrainNavError::InvalidConfig);
        }
        Ok(Self {
            cols,
            rows,
            resolution_m,
            elevations_m,
        })
    }
}

/// Guidance output for terrain-following flight.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TerrainGuidance {
    pub ground_elevation_m: f64,
    pub agl_m: f64,
    pub target_msl_m: f64,
    pub climb_rate_mps: f64,
    pub clearance_ok: bool,
}

impl DemGrid {
    /// Bilinearly interpolates terrain elevation at local `(x_m, y_m)`.
    pub fn sample_elevation(&self, x_m: f64, y_m: f64) -> Result<f64, TerrainNavError> {
        let max_x = (self.cols - 1) as f64 * self.resolution_m;
        let max_y = (self.rows - 1) as f64 * self.resolution_m;
        if x_m < 0.0
            || y_m < 0.0
            || x_m > max_x
            || y_m > max_y
            || !x_m.is_finite()
            || !y_m.is_finite()
        {
            return Err(TerrainNavError::OutOfBounds);
        }
        let gx = x_m / self.resolution_m;
        let gy = y_m / self.resolution_m;
        let ix = (gx.floor() as usize).min(self.cols - 2);
        let iy = (gy.floor() as usize).min(self.rows - 2);
        let fx = gx - ix as f64;
        let fy = gy - iy as f64;
        let idx = |cx: usize, cy: usize| cy * self.cols + cx;
        let e00 = self.elevations_m[idx(ix, iy)];
        let e10 = self.elevations_m[idx(ix + 1, iy)];
        let e01 = self.elevations_m[idx(ix, iy + 1)];
        let e11 = self.elevations_m[idx(ix + 1, iy + 1)];
        let top = e00 + fx * (e10 - e00);
        let bot = e01 + fx * (e11 - e01);
        Ok(top + fy * (bot - top))
    }
}

/// Computes terrain-following climb rate and clearance status.
pub fn compute_terrain_guidance(
    grid: &DemGrid,
    x_m: f64,
    y_m: f64,
    current_msl_m: f64,
    cfg: &TerrainNavConfig,
) -> Result<TerrainGuidance, TerrainNavError> {
    if !cfg.target_agl_m.is_finite()
        || !cfg.min_agl_m.is_finite()
        || !cfg.max_climb_rate_mps.is_finite()
        || !cfg.gain.is_finite()
        || !current_msl_m.is_finite()
        || cfg.target_agl_m <= 0.0
        || cfg.min_agl_m <= 0.0
        || cfg.min_agl_m > cfg.target_agl_m
        || cfg.max_climb_rate_mps <= 0.0
        || cfg.gain <= 0.0
    {
        return Err(TerrainNavError::InvalidConfig);
    }
    let ground_elevation_m = grid.sample_elevation(x_m, y_m)?;
    let agl_m = current_msl_m - ground_elevation_m;
    let target_msl_m = ground_elevation_m + cfg.target_agl_m;
    let climb_rate_mps = ((target_msl_m - current_msl_m) * cfg.gain)
        .clamp(-cfg.max_climb_rate_mps, cfg.max_climb_rate_mps);
    Ok(TerrainGuidance {
        ground_elevation_m,
        agl_m,
        target_msl_m,
        climb_rate_mps,
        clearance_ok: agl_m >= cfg.min_agl_m,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_grid() -> DemGrid {
        DemGrid::new(
            3,
            3,
            10.0,
            vec![0.0, 10.0, 20.0, 10.0, 20.0, 30.0, 20.0, 30.0, 40.0],
        )
        .unwrap()
    }

    #[test]
    fn bilinear_sampling_and_bounds() {
        let grid = sample_grid();
        assert!((grid.sample_elevation(5.0, 5.0).unwrap() - 10.0).abs() < 1e-6);
        assert_eq!(
            grid.sample_elevation(-1.0, 0.0),
            Err(TerrainNavError::OutOfBounds)
        );
        assert_eq!(
            grid.sample_elevation(21.0, 0.0),
            Err(TerrainNavError::OutOfBounds)
        );
    }

    #[test]
    fn guidance_clamps_climb_and_flags_clearance() {
        let grid = sample_grid();
        let cfg = TerrainNavConfig {
            target_agl_m: 30.0,
            min_agl_m: 15.0,
            max_climb_rate_mps: 5.0,
            gain: 1.0,
        };
        let low = compute_terrain_guidance(&grid, 10.0, 10.0, 25.0, &cfg).unwrap();
        assert!(!low.clearance_ok);
        assert!((low.climb_rate_mps - 5.0).abs() < 1e-6);
        let ok = compute_terrain_guidance(&grid, 10.0, 10.0, 50.0, &cfg).unwrap();
        assert!(ok.clearance_ok);
        assert!((ok.climb_rate_mps - 0.0).abs() < 1e-6);
    }

    #[test]
    fn rejects_invalid_grid_and_config() {
        assert_eq!(
            DemGrid::new(1, 2, 10.0, vec![0.0, 1.0]),
            Err(TerrainNavError::InvalidGridDimensions)
        );
        assert_eq!(
            DemGrid::new(2, 2, 0.0, vec![0.0; 4]),
            Err(TerrainNavError::NonPositiveResolution)
        );
        let grid = sample_grid();
        let bad = TerrainNavConfig {
            target_agl_m: 10.0,
            min_agl_m: 20.0,
            max_climb_rate_mps: 5.0,
            gain: 1.0,
        };
        assert_eq!(
            compute_terrain_guidance(&grid, 5.0, 5.0, 30.0, &bad),
            Err(TerrainNavError::InvalidConfig)
        );
    }

    #[test]
    fn rejects_non_finite_config_and_altitude() {
        let grid = sample_grid();
        let base = TerrainNavConfig {
            target_agl_m: 30.0,
            min_agl_m: 10.0,
            max_climb_rate_mps: 5.0,
            gain: 1.0,
        };
        let bad_configs = [
            TerrainNavConfig {
                max_climb_rate_mps: f64::NAN,
                ..base
            },
            TerrainNavConfig {
                target_agl_m: f64::NAN,
                ..base
            },
            TerrainNavConfig {
                min_agl_m: f64::NAN,
                ..base
            },
            TerrainNavConfig {
                gain: f64::NAN,
                ..base
            },
            TerrainNavConfig {
                gain: f64::INFINITY,
                ..base
            },
        ];
        for cfg in &bad_configs {
            assert_eq!(
                compute_terrain_guidance(&grid, 5.0, 5.0, 40.0, cfg),
                Err(TerrainNavError::InvalidConfig)
            );
        }
        for alt in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert_eq!(
                compute_terrain_guidance(&grid, 5.0, 5.0, alt, &base),
                Err(TerrainNavError::InvalidConfig)
            );
        }
    }

    #[test]
    fn rejects_non_finite_dem_elevations() {
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert_eq!(
                DemGrid::new(2, 2, 10.0, vec![0.0, bad, 1.0, 2.0]),
                Err(TerrainNavError::InvalidConfig)
            );
        }
    }
}
