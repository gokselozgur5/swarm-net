//! 3D multi-hop relay chain placement along a link corridor.

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Point3D {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RelayConfig {
    pub max_hop_distance_m: f64,
    pub min_altitude_m: f64,
    pub max_relays: usize,
}

#[derive(Debug, Clone, PartialEq)]
pub struct RelayPlan {
    pub relays: Vec<Point3D>,
    pub hop_count: usize,
    pub hop_distance_m: f64,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum RelayError {
    InvalidInput(&'static str),
    ExceedsMaxRelays { needed: usize, max_relays: usize },
}

fn is_finite_point(p: Point3D) -> bool {
    p.x.is_finite() && p.y.is_finite() && p.z.is_finite()
}

pub fn validate_inputs(src: Point3D, dst: Point3D, cfg: &RelayConfig) -> Result<(), RelayError> {
    if !is_finite_point(src) || !is_finite_point(dst) {
        return Err(RelayError::InvalidInput("endpoints must be finite"));
    }
    if !cfg.max_hop_distance_m.is_finite() || cfg.max_hop_distance_m <= 0.0 {
        return Err(RelayError::InvalidInput("max_hop_distance_m must be > 0"));
    }
    if !cfg.min_altitude_m.is_finite() || cfg.min_altitude_m < 0.0 {
        return Err(RelayError::InvalidInput("min_altitude_m must be >= 0"));
    }
    Ok(())
}

fn distance_3d(a: Point3D, b: Point3D) -> f64 {
    let dx = b.x - a.x;
    let dy = b.y - a.y;
    let dz = b.z - a.z;
    (dx * dx + dy * dy + dz * dz).sqrt()
}

pub fn plan_relay_chain(
    src: Point3D,
    dst: Point3D,
    cfg: &RelayConfig,
) -> Result<RelayPlan, RelayError> {
    validate_inputs(src, dst, cfg)?;
    let total_dist = distance_3d(src, dst);
    if total_dist == 0.0 || total_dist <= cfg.max_hop_distance_m {
        return Ok(RelayPlan {
            relays: Vec::new(),
            hop_count: 1,
            hop_distance_m: total_dist,
        });
    }
    let hop_count = (total_dist / cfg.max_hop_distance_m).ceil() as usize;
    let needed = hop_count - 1;
    if needed > cfg.max_relays {
        return Err(RelayError::ExceedsMaxRelays {
            needed,
            max_relays: cfg.max_relays,
        });
    }
    let relays = (1..hop_count)
        .map(|i| {
            let t = (i as f64) / (hop_count as f64);
            Point3D {
                x: src.x + (dst.x - src.x) * t,
                y: src.y + (dst.y - src.y) * t,
                z: (src.z + (dst.z - src.z) * t).max(cfg.min_altitude_m),
            }
        })
        .collect();
    Ok(RelayPlan {
        relays,
        hop_count,
        hop_distance_m: total_dist / (hop_count as f64),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pt(x: f64, y: f64, z: f64) -> Point3D {
        Point3D { x, y, z }
    }

    #[test]
    fn direct_link_needs_no_relays() {
        let cfg = RelayConfig {
            max_hop_distance_m: 100.0,
            min_altitude_m: 10.0,
            max_relays: 5,
        };
        let plan = plan_relay_chain(pt(0.0, 0.0, 20.0), pt(60.0, 0.0, 20.0), &cfg).unwrap();
        assert_eq!(plan.hop_count, 1);
        assert!(plan.relays.is_empty());
        assert!((plan.hop_distance_m - 60.0).abs() < 1e-9);
    }

    #[test]
    fn multi_hop_places_relays_with_altitude_clearance() {
        let cfg = RelayConfig {
            max_hop_distance_m: 100.0,
            min_altitude_m: 25.0,
            max_relays: 5,
        };
        let plan = plan_relay_chain(pt(0.0, 0.0, 10.0), pt(300.0, 0.0, 10.0), &cfg).unwrap();
        assert_eq!(plan.hop_count, 3);
        assert_eq!(plan.relays.len(), 2);
        assert!((plan.relays[0].x - 100.0).abs() < 1e-9);
        assert!((plan.relays[0].z - 25.0).abs() < 1e-9);
    }

    #[test]
    fn rejects_invalid_and_excess_relays() {
        let cfg = RelayConfig {
            max_hop_distance_m: 50.0,
            min_altitude_m: 0.0,
            max_relays: 1,
        };
        assert!(matches!(
            plan_relay_chain(pt(f64::NAN, 0.0, 0.0), pt(10.0, 0.0, 0.0), &cfg),
            Err(RelayError::InvalidInput(_))
        ));
        assert!(matches!(
            plan_relay_chain(pt(0.0, 0.0, 0.0), pt(200.0, 0.0, 0.0), &cfg),
            Err(RelayError::ExceedsMaxRelays {
                needed: 3,
                max_relays: 1
            })
        ));
    }
}
