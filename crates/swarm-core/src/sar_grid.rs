//! Search and Rescue (SAR) grid partitioning and lawnmower coverage planner.

/// Configuration for a rectangular SAR search area.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SarGridConfig {
    pub origin_x: f64,
    pub origin_y: f64,
    pub width_m: f64,
    pub height_m: f64,
    pub cell_size_m: f64,
    pub altitude_m: f64,
}

/// A discrete search sector in the SAR grid.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SarSector {
    pub id: usize,
    pub row: usize,
    pub col: usize,
    pub center_x: f64,
    pub center_y: f64,
    pub visited: bool,
}

/// Errors returned by [`SarGridPlanner`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SarGridError {
    InvalidDimensions,
    InvalidCellSize,
    InvalidAgentCount,
}

/// Deterministic SAR grid planner with sector partitioning and coverage tracking.
#[derive(Debug, Clone)]
pub struct SarGridPlanner {
    config: SarGridConfig,
    rows: usize,
    cols: usize,
    sectors: Vec<SarSector>,
}

/// Maximum number of sectors permitted in a single SAR grid.
pub const MAX_GRID_SECTORS: usize = 1_000_000;

impl SarGridPlanner {
    /// Builds a SAR grid from `config`, validating dimensions and cell size.
    pub fn new(config: SarGridConfig) -> Result<Self, SarGridError> {
        if !config.origin_x.is_finite()
            || !config.origin_y.is_finite()
            || !config.altitude_m.is_finite()
            || !config.width_m.is_finite()
            || !config.height_m.is_finite()
            || config.width_m <= 0.0
            || config.height_m <= 0.0
        {
            return Err(SarGridError::InvalidDimensions);
        }
        if !config.cell_size_m.is_finite() || config.cell_size_m <= 0.0 {
            return Err(SarGridError::InvalidCellSize);
        }
        let cols_f = (config.width_m / config.cell_size_m).ceil();
        let rows_f = (config.height_m / config.cell_size_m).ceil();
        let max_f = MAX_GRID_SECTORS as f64;
        if !cols_f.is_finite() || !rows_f.is_finite() || cols_f > max_f || rows_f > max_f {
            return Err(SarGridError::InvalidDimensions);
        }
        let cols = cols_f as usize;
        let rows = rows_f as usize;
        let total = rows
            .checked_mul(cols)
            .filter(|&n| n > 0 && n <= MAX_GRID_SECTORS)
            .ok_or(SarGridError::InvalidDimensions)?;
        let mut sectors = Vec::with_capacity(total);
        for row in 0..rows {
            for col in 0..cols {
                let id = row * cols + col;
                let center_x = config.origin_x + (col as f64 + 0.5) * config.cell_size_m;
                let center_y = config.origin_y + (row as f64 + 0.5) * config.cell_size_m;
                sectors.push(SarSector {
                    id,
                    row,
                    col,
                    center_x,
                    center_y,
                    visited: false,
                });
            }
        }
        Ok(Self {
            config,
            rows,
            cols,
            sectors,
        })
    }

    /// Returns the grid dimensions as `(rows, cols)`.
    pub fn dimensions(&self) -> (usize, usize) {
        (self.rows, self.cols)
    }

    /// Returns all sectors in row-major order.
    pub fn sectors(&self) -> &[SarSector] {
        &self.sectors
    }

    /// Generates lawnmower (boustrophedon) `[x, y, z]` waypoints evenly partitioned across `agent_count` paths.
    pub fn lawnmower_waypoints(
        &self,
        agent_count: usize,
    ) -> Result<Vec<Vec<[f64; 3]>>, SarGridError> {
        if agent_count == 0 {
            return Err(SarGridError::InvalidAgentCount);
        }
        let mut ordered = Vec::with_capacity(self.sectors.len());
        for row in 0..self.rows {
            let cols_iter: Box<dyn Iterator<Item = usize>> = if row % 2 == 0 {
                Box::new(0..self.cols)
            } else {
                Box::new((0..self.cols).rev())
            };
            for col in cols_iter {
                let s = &self.sectors[row * self.cols + col];
                ordered.push([s.center_x, s.center_y, self.config.altitude_m]);
            }
        }
        let n = ordered.len();
        let base = n / agent_count;
        let extra = n % agent_count;
        let mut paths = Vec::with_capacity(agent_count);
        let mut start = 0;
        for i in 0..agent_count {
            let len = base + usize::from(i < extra);
            paths.push(ordered[start..start + len].to_vec());
            start += len;
        }
        Ok(paths)
    }

    /// Marks sector `id` as visited; returns `true` if the sector exists.
    pub fn mark_visited(&mut self, id: usize) -> bool {
        if let Some(sector) = self.sectors.get_mut(id) {
            sector.visited = true;
            return true;
        }
        false
    }

    /// Returns the fraction of visited sectors in `[0.0, 1.0]`.
    pub fn coverage_ratio(&self) -> f64 {
        let visited = self.sectors.iter().filter(|s| s.visited).count();
        visited as f64 / self.sectors.len() as f64
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_config() -> SarGridConfig {
        SarGridConfig {
            origin_x: 0.0,
            origin_y: 0.0,
            width_m: 20.0,
            height_m: 20.0,
            cell_size_m: 10.0,
            altitude_m: 30.0,
        }
    }

    #[test]
    fn grid_dimensions_and_lawnmower_order() {
        let planner = SarGridPlanner::new(sample_config()).unwrap();
        assert_eq!(planner.dimensions(), (2, 2));
        let paths = planner.lawnmower_waypoints(1).unwrap();
        assert_eq!(paths.len(), 1);
        assert_eq!(paths[0][0], [5.0, 5.0, 30.0]);
        assert_eq!(paths[0][1], [15.0, 5.0, 30.0]);
        assert_eq!(paths[0][2], [15.0, 15.0, 30.0]);
        assert_eq!(paths[0][3], [5.0, 15.0, 30.0]);
    }

    #[test]
    fn coverage_tracking_and_validation() {
        let mut planner = SarGridPlanner::new(sample_config()).unwrap();
        assert_eq!(planner.coverage_ratio(), 0.0);
        assert!(planner.mark_visited(0));
        assert!(planner.mark_visited(2));
        assert!(!planner.mark_visited(99));
        assert!((planner.coverage_ratio() - 0.5).abs() < f64::EPSILON);
        assert_eq!(
            planner.lawnmower_waypoints(0),
            Err(SarGridError::InvalidAgentCount)
        );
    }

    #[test]
    fn rejects_non_finite_and_unbounded_grid_configs() {
        let base = sample_config();
        let bad_dims = [
            SarGridConfig {
                width_m: f64::NAN,
                ..base
            },
            SarGridConfig {
                height_m: f64::NAN,
                ..base
            },
            SarGridConfig {
                origin_x: f64::NAN,
                ..base
            },
            SarGridConfig {
                altitude_m: f64::NAN,
                ..base
            },
            SarGridConfig {
                width_m: f64::INFINITY,
                ..base
            },
            SarGridConfig {
                width_m: 10_000.0,
                height_m: 10_000.0,
                cell_size_m: 0.001,
                ..base
            },
        ];
        for cfg in bad_dims {
            assert_eq!(
                SarGridPlanner::new(cfg).unwrap_err(),
                SarGridError::InvalidDimensions
            );
        }
        for cell_size_m in [f64::NAN, f64::INFINITY] {
            let cfg = SarGridConfig {
                cell_size_m,
                ..base
            };
            assert_eq!(
                SarGridPlanner::new(cfg).unwrap_err(),
                SarGridError::InvalidCellSize
            );
        }
    }

    #[test]
    fn lawnmower_waypoints_balances_across_all_agents() {
        let cfg = SarGridConfig {
            width_m: 30.0,
            height_m: 20.0,
            ..sample_config()
        };
        let planner = SarGridPlanner::new(cfg).unwrap();
        let paths = planner.lawnmower_waypoints(4).unwrap();
        let lens: Vec<usize> = paths.iter().map(Vec::len).collect();
        assert_eq!(lens, vec![2, 2, 1, 1]);

        let large_cfg = SarGridConfig {
            width_m: 100.0,
            height_m: 100.0,
            ..sample_config()
        };
        let large = SarGridPlanner::new(large_cfg).unwrap();
        let large_paths = large.lawnmower_waypoints(30).unwrap();
        assert_eq!(large_paths.len(), 30);
        assert_eq!(large_paths.iter().filter(|p| p.len() == 4).count(), 10);
        assert_eq!(large_paths.iter().filter(|p| p.len() == 3).count(), 20);

        let small = SarGridPlanner::new(sample_config()).unwrap();
        let small_paths = small.lawnmower_waypoints(6).unwrap();
        let small_lens: Vec<usize> = small_paths.iter().map(Vec::len).collect();
        assert_eq!(small_lens, vec![1, 1, 1, 1, 0, 0]);
    }
}
