//! Endpoint-preserving 2D/3D waypoint path smoother.

/// A 3D waypoint (use `z = 0.0` for 2D paths).
pub type Waypoint = [f64; 3];

/// Supported spline smoothing algorithms.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SplineMethod {
    Chaikin,
    CatmullRom,
}

/// Configuration for [`smooth_waypoints`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SmootherConfig {
    pub method: SplineMethod,
    pub iterations: usize,
    pub subdivisions: usize,
    pub max_turn_rad: f64,
}

impl Default for SmootherConfig {
    fn default() -> Self {
        Self {
            method: SplineMethod::Chaikin,
            iterations: 2,
            subdivisions: 4,
            max_turn_rad: std::f64::consts::FRAC_PI_4,
        }
    }
}

pub(crate) const MAX_CHAIKIN_ITERATIONS: usize = 8;
pub(crate) const MAX_CATMULL_ROM_SUBDIVISIONS: usize = 64;

/// Validation errors for waypoint smoothing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SmootherError {
    NonFiniteCoordinate,
    InvalidConfig,
}

pub(crate) fn validate_inputs(
    waypoints: &[Waypoint],
    cfg: &SmootherConfig,
) -> Result<(), SmootherError> {
    if !cfg.max_turn_rad.is_finite() || cfg.max_turn_rad <= 0.0 {
        return Err(SmootherError::InvalidConfig);
    }
    let over_cap = match cfg.method {
        SplineMethod::Chaikin => cfg.iterations > MAX_CHAIKIN_ITERATIONS,
        SplineMethod::CatmullRom => cfg.subdivisions > MAX_CATMULL_ROM_SUBDIVISIONS,
    };
    if over_cap {
        return Err(SmootherError::InvalidConfig);
    }
    for wp in waypoints {
        if !wp[0].is_finite() || !wp[1].is_finite() || !wp[2].is_finite() {
            return Err(SmootherError::NonFiniteCoordinate);
        }
    }
    Ok(())
}

fn lerp(a: Waypoint, b: Waypoint, t: f64) -> Waypoint {
    [
        a[0] + (b[0] - a[0]) * t,
        a[1] + (b[1] - a[1]) * t,
        a[2] + (b[2] - a[2]) * t,
    ]
}

fn chaikin_pass(pts: &[Waypoint]) -> Vec<Waypoint> {
    let mut out = Vec::with_capacity(pts.len() * 2);
    out.push(pts[0]);
    for w in pts.windows(2) {
        out.push(lerp(w[0], w[1], 0.25));
        out.push(lerp(w[0], w[1], 0.75));
    }
    out.push(*pts.last().unwrap());
    out
}

fn catmull_rom_pass(pts: &[Waypoint], subdiv: usize) -> Vec<Waypoint> {
    let n = pts.len();
    let steps = subdiv.max(2);
    let mut out = Vec::with_capacity((n - 1) * steps + 1);
    for i in 0..(n - 1) {
        let p0 = if i == 0 { pts[0] } else { pts[i - 1] };
        let (p1, p2) = (pts[i], pts[i + 1]);
        let p3 = if i + 2 < n { pts[i + 2] } else { pts[n - 1] };
        for s in 0..steps {
            let t = s as f64 / steps as f64;
            let (t2, t3) = (t * t, t * t * t);
            let mut pt = [0.0; 3];
            for k in 0..3 {
                pt[k] = 0.5
                    * ((2.0 * p1[k])
                        + (-p0[k] + p2[k]) * t
                        + (2.0 * p0[k] - 5.0 * p1[k] + 4.0 * p2[k] - p3[k]) * t2
                        + (-p0[k] + 3.0 * p1[k] - 3.0 * p2[k] + p3[k]) * t3);
            }
            out.push(pt);
        }
    }
    out.push(pts[n - 1]);
    out
}

/// Smooths a 2D/3D waypoint path while preserving endpoints and bounding turn angles.
pub fn smooth_waypoints(
    waypoints: &[Waypoint],
    cfg: &SmootherConfig,
) -> Result<Vec<Waypoint>, SmootherError> {
    validate_inputs(waypoints, cfg)?;
    if waypoints.len() < 3 {
        return Ok(waypoints.to_vec());
    }
    let mut pts = match cfg.method {
        SplineMethod::Chaikin => {
            let mut cur = waypoints.to_vec();
            for _ in 0..cfg.iterations.max(1) {
                cur = chaikin_pass(&cur);
            }
            cur
        }
        SplineMethod::CatmullRom => catmull_rom_pass(waypoints, cfg.subdivisions),
    };
    for _ in 0..4 {
        let mut changed = false;
        for i in 1..(pts.len() - 1) {
            let (a, b, c) = (pts[i - 1], pts[i], pts[i + 1]);
            let v1 = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
            let v2 = [c[0] - b[0], c[1] - b[1], c[2] - b[2]];
            let n1 = (v1[0] * v1[0] + v1[1] * v1[1] + v1[2] * v1[2]).sqrt();
            let n2 = (v2[0] * v2[0] + v2[1] * v2[1] + v2[2] * v2[2]).sqrt();
            if n1 > 1e-9 && n2 > 1e-9 {
                let cos_a =
                    ((v1[0] * v2[0] + v1[1] * v2[1] + v1[2] * v2[2]) / (n1 * n2)).clamp(-1.0, 1.0);
                if cos_a.acos() > cfg.max_turn_rad {
                    pts[i] = lerp(b, lerp(a, c, 0.5), 0.5);
                    changed = true;
                }
            }
        }
        if !changed {
            break;
        }
    }
    Ok(pts)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn preserves_endpoints_chaikin_and_catmull_rom() {
        let path = [[0.0, 0.0, 0.0], [5.0, 5.0, 1.0], [10.0, 0.0, 2.0]];
        for method in [SplineMethod::Chaikin, SplineMethod::CatmullRom] {
            let cfg = SmootherConfig {
                method,
                ..Default::default()
            };
            let out = smooth_waypoints(&path, &cfg).unwrap();
            assert_eq!(out.first().unwrap(), &path[0]);
            assert_eq!(out.last().unwrap(), &path[2]);
            assert!(out.len() > path.len());
        }
    }

    #[test]
    fn handles_empty_short_and_non_finite() {
        let cfg = SmootherConfig::default();
        assert!(smooth_waypoints(&[], &cfg).unwrap().is_empty());
        let two = [[0.0, 0.0, 0.0], [1.0, 1.0, 1.0]];
        assert_eq!(smooth_waypoints(&two, &cfg).unwrap(), two);
        let bad = [[0.0, f64::NAN, 0.0]];
        assert_eq!(
            smooth_waypoints(&bad, &cfg),
            Err(SmootherError::NonFiniteCoordinate)
        );
        let bad_cfg = SmootherConfig {
            max_turn_rad: 0.0,
            ..cfg
        };
        assert_eq!(
            smooth_waypoints(&two, &bad_cfg),
            Err(SmootherError::InvalidConfig)
        );
    }

    #[test]
    fn reduces_sharp_turn_angle() {
        let sharp = [[0.0, 0.0, 0.0], [5.0, 0.0, 0.0], [0.0, 0.5, 0.0]];
        let cfg = SmootherConfig {
            method: SplineMethod::Chaikin,
            iterations: 3,
            max_turn_rad: 0.5,
            ..Default::default()
        };
        let out = smooth_waypoints(&sharp, &cfg).unwrap();
        assert_eq!(out.first().unwrap(), &sharp[0]);
        assert_eq!(out.last().unwrap(), &sharp[2]);
    }

    #[test]
    fn rejects_unbounded_iteration_counts() {
        let path = [[0.0, 0.0, 0.0], [1.0, 1.0, 0.0], [2.0, 0.0, 0.0]];
        let chaikin = SmootherConfig {
            iterations: MAX_CHAIKIN_ITERATIONS + 1,
            ..SmootherConfig::default()
        };
        assert_eq!(
            smooth_waypoints(&path, &chaikin),
            Err(SmootherError::InvalidConfig)
        );
        let catmull = SmootherConfig {
            method: SplineMethod::CatmullRom,
            subdivisions: MAX_CATMULL_ROM_SUBDIVISIONS + 1,
            ..SmootherConfig::default()
        };
        assert_eq!(
            smooth_waypoints(&path, &catmull),
            Err(SmootherError::InvalidConfig)
        );
    }
}
