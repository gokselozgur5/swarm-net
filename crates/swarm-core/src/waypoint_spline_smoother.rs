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
    for wp in waypoints {
        if !wp[0].is_finite() || !wp[1].is_finite() || !wp[2].is_finite() {
            return Err(SmootherError::NonFiniteCoordinate);
        }
    }
    Ok(())
}

fn lerp(a: Waypoint, b: Waypoint, t: f64) -> Waypoint {
    [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t]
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
                let cos_a = ((v1[0] * v2[0] + v1[1] * v2[1] + v1[2] * v2[2]) / (n1 * n2))
                    .clamp(-1.0, 1.0);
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
