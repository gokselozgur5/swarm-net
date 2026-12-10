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
