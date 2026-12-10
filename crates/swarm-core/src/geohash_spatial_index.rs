use std::collections::{HashMap, HashSet};

/// Uniform grid cell size in meters.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GridConfig {
    pub cell_size_m: f64,
}

/// One planar point keyed by a unique id.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GridPoint {
    pub id: u32,
    pub x_m: f64,
    pub y_m: f64,
}

/// Reject a bad cell size, non-finite coordinates, duplicate ids, or a bad radius.
pub fn validate_grid(
    config: GridConfig,
    points: &[GridPoint],
    radius_m: f64,
) -> Result<(), String> {
    if !config.cell_size_m.is_finite() || config.cell_size_m <= 0.0 {
        return Err("cell_size_m must be finite and > 0".to_string());
    }
    let mut seen = HashSet::with_capacity(points.len());
    for point in points {
        if !point.x_m.is_finite() {
            return Err("x_m must be finite".to_string());
        }
        if !point.y_m.is_finite() {
            return Err("y_m must be finite".to_string());
        }
        if !seen.insert(point.id) {
            return Err(format!("duplicate id {}", point.id));
        }
    }
    if !radius_m.is_finite() || radius_m < 0.0 {
        return Err("radius_m must be finite and >= 0".to_string());
    }
    Ok(())
}

/// Ids inside `radius_m` of `query_id`, nearest cells only, sorted ascending.
pub fn neighbors(
    config: GridConfig,
    points: &[GridPoint],
    query_id: u32,
    radius_m: f64,
) -> Result<Vec<u32>, String> {
    validate_grid(config, points, radius_m)?;
    let query = points
        .iter()
        .find(|point| point.id == query_id)
        .copied()
        .ok_or_else(|| format!("unknown id {query_id}"))?;
    let cell_of = |x_m: f64, y_m: f64| {
        (
            x_m.div_euclid(config.cell_size_m) as i32,
            y_m.div_euclid(config.cell_size_m) as i32,
        )
    };
    let query_cell = cell_of(query.x_m, query.y_m);
    let ring = (radius_m / config.cell_size_m).ceil() as i32;
    let mut cells: HashMap<(i32, i32), Vec<GridPoint>> = HashMap::new();
    for point in points {
        cells
            .entry(cell_of(point.x_m, point.y_m))
            .or_default()
            .push(*point);
    }
    let mut ids = Vec::new();
    for cx in (query_cell.0 - ring)..=(query_cell.0 + ring) {
        for cy in (query_cell.1 - ring)..=(query_cell.1 + ring) {
            let Some(bucket) = cells.get(&(cx, cy)) else {
                continue;
            };
            for point in bucket {
                if point.id == query_id {
                    continue;
                }
                let dx = point.x_m - query.x_m;
                let dy = point.y_m - query.y_m;
                if (dx * dx + dy * dy).sqrt() <= radius_m {
                    ids.push(point.id);
                }
            }
        }
    }
    ids.sort_unstable();
    Ok(ids)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn point(id: u32, x_m: f64, y_m: f64) -> GridPoint {
        GridPoint { id, x_m, y_m }
    }

    fn sample() -> Vec<GridPoint> {
        vec![point(1, 0.0, 0.0), point(2, 3.0, 0.0), point(3, 10.0, 0.0)]
    }

    #[test]
    fn test_rejects_bad_inputs() {
        let ok = GridConfig { cell_size_m: 1.0 };
        assert!(validate_grid(GridConfig { cell_size_m: 0.0 }, &[], 1.0).is_err());
        assert!(validate_grid(ok, &[point(1, f64::NAN, 0.0)], 1.0).is_err());
        assert!(validate_grid(ok, &[point(1, 0.0, 0.0), point(1, 1.0, 0.0)], 1.0).is_err());
        assert!(validate_grid(ok, &[point(1, 0.0, 0.0)], -1.0).is_err());
        assert!(neighbors(ok, &[point(1, 0.0, 0.0)], 9, 1.0).is_err());
    }

    #[test]
    fn test_radius_five_returns_only_near_id() {
        let config = GridConfig { cell_size_m: 1.0 };
        assert_eq!(neighbors(config, &sample(), 1, 5.0).unwrap(), vec![2]);
    }

    #[test]
    fn test_radius_ten_returns_both_ids() {
        let config = GridConfig { cell_size_m: 1.0 };
        assert_eq!(neighbors(config, &sample(), 1, 10.0).unwrap(), vec![2, 3]);
    }

    #[test]
    fn test_zero_radius_excludes_others() {
        let config = GridConfig { cell_size_m: 1.0 };
        assert_eq!(
            neighbors(config, &sample(), 2, 0.0).unwrap(),
            Vec::<u32>::new()
        );
    }
}
