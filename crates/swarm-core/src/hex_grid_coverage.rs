//! Axial/cube hexagonal grid converter and multi-UAV circular sensor coverage planner.

/// Axial hexagonal grid coordinate `(q, r)`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct HexCoord {
    pub q: i32,
    pub r: i32,
}

/// Errors returned by hexagonal grid configuration and coverage planning.
#[derive(Debug, Clone, PartialEq)]
pub enum HexGridError {
    InvalidHexRadius,
    InvalidSensor,
}

/// Configuration for a pointy-top hexagonal grid.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HexGridConfig {
    pub hex_radius_m: f64,
}

impl HexGridConfig {
    /// Create a validated hexagonal grid configuration.
    pub fn new(hex_radius_m: f64) -> Result<Self, HexGridError> {
        if !hex_radius_m.is_finite() || hex_radius_m <= 0.0 {
            return Err(HexGridError::InvalidHexRadius);
        }
        Ok(Self { hex_radius_m })
    }
}

/// UAV position and circular sensor footprint in meters.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct UavSensor {
    pub id: usize,
    pub x_m: f64,
    pub y_m: f64,
    pub sensor_radius_m: f64,
}

const SQRT_3: f64 = 1.732_050_807_568_877_2;

/// Convert axial hex coordinates to pointy-top 2D Cartesian meters.
pub fn axial_to_cartesian(coord: HexCoord, cfg: &HexGridConfig) -> (f64, f64) {
    let x = cfg.hex_radius_m * SQRT_3 * (coord.q as f64 + coord.r as f64 * 0.5);
    let y = cfg.hex_radius_m * 1.5 * (coord.r as f64);
    (x, y)
}

/// Convert 2D Cartesian meters to nearest pointy-top axial hex coordinate.
pub fn cartesian_to_axial(x_m: f64, y_m: f64, cfg: &HexGridConfig) -> HexCoord {
    let qf = (SQRT_3 / 3.0 * x_m - y_m / 3.0) / cfg.hex_radius_m;
    let rf = (2.0 / 3.0 * y_m) / cfg.hex_radius_m;
    cube_round(qf, rf)
}

fn cube_round(qf: f64, rf: f64) -> HexCoord {
    let sf = -qf - rf;
    let (mut rq, mut rr, rs) = (qf.round(), rf.round(), sf.round());
    let (dq, dr, ds) = ((rq - qf).abs(), (rr - rf).abs(), (rs - sf).abs());
    if dq > dr && dq > ds {
        rq = -rr - rs;
    } else if dr > ds {
        rr = -rq - rs;
    }
    HexCoord {
        q: rq as i32,
        r: rr as i32,
    }
}

/// Compute hex-grid Manhattan distance between two axial coordinates.
pub fn cube_distance(a: HexCoord, b: HexCoord) -> i32 {
    let dq = (a.q - b.q).abs();
    let dr = (a.r - b.r).abs();
    let ds = ((a.q + a.r) - (b.q + b.r)).abs();
    dq.max(dr).max(ds)
}

/// Enumerate all axial hex cells within `radius` steps of `center`.
pub fn hex_disk(center: HexCoord, radius: i32) -> Vec<HexCoord> {
    if radius < 0 {
        return Vec::new();
    }
    let mut cells = Vec::new();
    for dq in -radius..=radius {
        let r1 = (-radius).max(-dq - radius);
        let r2 = radius.min(-dq + radius);
        for dr in r1..=r2 {
            cells.push(HexCoord {
                q: center.q + dq,
                r: center.r + dr,
            });
        }
    }
    cells
}

/// Plan unique sorted hex cells covered by circular UAV sensors.
pub fn plan_uav_coverage(
    uavs: &[UavSensor],
    cfg: &HexGridConfig,
) -> Result<Vec<HexCoord>, HexGridError> {
    let mut covered = std::collections::BTreeSet::new();
    for uav in uavs {
        if !uav.x_m.is_finite()
            || !uav.y_m.is_finite()
            || !uav.sensor_radius_m.is_finite()
            || uav.sensor_radius_m < 0.0
        {
            return Err(HexGridError::InvalidSensor);
        }
        let center = cartesian_to_axial(uav.x_m, uav.y_m, cfg);
        let max_k = (uav.sensor_radius_m / cfg.hex_radius_m).ceil() as i32 + 1;
        for cell in hex_disk(center, max_k) {
            let (cx, cy) = axial_to_cartesian(cell, cfg);
            if (cx - uav.x_m).hypot(cy - uav.y_m) <= uav.sensor_radius_m {
                covered.insert(cell);
            }
        }
    }
    Ok(covered.into_iter().collect())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_invalid_radius_and_sensor_guards() {
        assert_eq!(HexGridConfig::new(0.0), Err(HexGridError::InvalidHexRadius));
        assert_eq!(
            HexGridConfig::new(f64::NAN),
            Err(HexGridError::InvalidHexRadius)
        );
        let cfg = HexGridConfig::new(10.0).unwrap();
        let bad = [UavSensor {
            id: 1,
            x_m: f64::INFINITY,
            y_m: 0.0,
            sensor_radius_m: 5.0,
        }];
        assert_eq!(
            plan_uav_coverage(&bad, &cfg),
            Err(HexGridError::InvalidSensor)
        );
    }

    #[test]
    fn test_axial_cartesian_roundtrip_and_distance() {
        let cfg = HexGridConfig::new(10.0).unwrap();
        let orig = HexCoord { q: 3, r: -2 };
        let (x, y) = axial_to_cartesian(orig, &cfg);
        assert_eq!(cartesian_to_axial(x, y, &cfg), orig);
        assert_eq!(cube_distance(HexCoord { q: 0, r: 0 }, orig), 3);
    }

    #[test]
    fn test_hex_disk_and_multi_uav_coverage() {
        let cfg = HexGridConfig::new(10.0).unwrap();
        assert_eq!(hex_disk(HexCoord { q: 0, r: 0 }, 1).len(), 7);
        assert!(hex_disk(HexCoord { q: 0, r: 0 }, -1).is_empty());
        let uavs = [
            UavSensor {
                id: 1,
                x_m: 0.0,
                y_m: 0.0,
                sensor_radius_m: 18.0,
            },
            UavSensor {
                id: 2,
                x_m: 0.0,
                y_m: 0.0,
                sensor_radius_m: 18.0,
            },
        ];
        let cov = plan_uav_coverage(&uavs, &cfg).unwrap();
        assert_eq!(cov.len(), 7);
    }
}
