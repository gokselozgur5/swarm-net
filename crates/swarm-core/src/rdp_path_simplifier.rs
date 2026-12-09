//! Ramer-Douglas-Peucker 2D/3D waypoint polyline simplifier.

use core::fmt;

/// A 3D waypoint coordinate in meters (use `z = 0.0` for 2D paths).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RdpWaypoint {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl RdpWaypoint {
    /// Creates a new 3D waypoint.
    pub const fn new(x: f64, y: f64, z: f64) -> Self {
        Self { x, y, z }
    }
}

/// Validation errors for RDP path simplification.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RdpError {
    NegativeEpsilon,
    NonFiniteEpsilon,
    NonFiniteWaypoint { index: usize },
}

impl fmt::Display for RdpError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NegativeEpsilon => write!(f, "epsilon must be non-negative"),
            Self::NonFiniteEpsilon => write!(f, "epsilon must be finite"),
            Self::NonFiniteWaypoint { index } => write!(f, "waypoint {index} is non-finite"),
        }
    }
}

impl std::error::Error for RdpError {}

/// Validates epsilon tolerance and finite coordinates for all waypoints.
pub fn validate_rdp_inputs(waypoints: &[RdpWaypoint], epsilon: f64) -> Result<(), RdpError> {
    if !epsilon.is_finite() {
        return Err(RdpError::NonFiniteEpsilon);
    }
    if epsilon < 0.0 {
        return Err(RdpError::NegativeEpsilon);
    }
    for (index, wp) in waypoints.iter().enumerate() {
        if !(wp.x.is_finite() && wp.y.is_finite() && wp.z.is_finite()) {
            return Err(RdpError::NonFiniteWaypoint { index });
        }
    }
    Ok(())
}

/// Computes the Euclidean distance from `point` to the 3D segment `[start, end]`.
pub fn point_to_segment_distance_3d(
    point: RdpWaypoint,
    start: RdpWaypoint,
    end: RdpWaypoint,
) -> f64 {
    let abx = end.x - start.x;
    let aby = end.y - start.y;
    let abz = end.z - start.z;
    let len_sq = abx * abx + aby * aby + abz * abz;
    if len_sq <= f64::EPSILON {
        let dx = point.x - start.x;
        let dy = point.y - start.y;
        let dz = point.z - start.z;
        return (dx * dx + dy * dy + dz * dz).sqrt();
    }
    let apx = point.x - start.x;
    let apy = point.y - start.y;
    let apz = point.z - start.z;
    let t = ((apx * abx + apy * aby + apz * abz) / len_sq).clamp(0.0, 1.0);
    let dx = point.x - (start.x + t * abx);
    let dy = point.y - (start.y + t * aby);
    let dz = point.z - (start.z + t * abz);
    (dx * dx + dy * dy + dz * dz).sqrt()
}

/// Simplifies a 2D/3D waypoint polyline using iterative Ramer-Douglas-Peucker.
pub fn simplify_rdp_3d(
    waypoints: &[RdpWaypoint],
    epsilon: f64,
) -> Result<Vec<RdpWaypoint>, RdpError> {
    validate_rdp_inputs(waypoints, epsilon)?;
    if waypoints.len() <= 2 {
        return Ok(waypoints.to_vec());
    }
    let mut keep = vec![false; waypoints.len()];
    keep[0] = true;
    keep[waypoints.len() - 1] = true;
    let mut stack = vec![(0usize, waypoints.len() - 1)];
    while let Some((start, end)) = stack.pop() {
        if end <= start + 1 {
            continue;
        }
        let (mut max_dist, mut max_idx) = (0.0, start);
        for (i, &wp) in waypoints.iter().enumerate().take(end).skip(start + 1) {
            let d = point_to_segment_distance_3d(wp, waypoints[start], waypoints[end]);
            if d > max_dist {
                max_dist = d;
                max_idx = i;
            }
        }
        if max_dist > epsilon && max_idx > start {
            keep[max_idx] = true;
            stack.push((start, max_idx));
            stack.push((max_idx, end));
        }
    }
    Ok(waypoints
        .iter()
        .enumerate()
        .filter_map(|(i, &wp)| keep[i].then_some(wp))
        .collect())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_negative_and_non_finite_inputs() {
        let valid = [RdpWaypoint::new(0.0, 0.0, 0.0)];
        assert_eq!(
            simplify_rdp_3d(&valid, -0.1),
            Err(RdpError::NegativeEpsilon)
        );
        assert_eq!(
            simplify_rdp_3d(&valid, f64::NAN),
            Err(RdpError::NonFiniteEpsilon)
        );
        let bad_wp = [
            RdpWaypoint::new(0.0, 0.0, 0.0),
            RdpWaypoint::new(1.0, f64::INFINITY, 0.0),
        ];
        assert_eq!(
            simplify_rdp_3d(&bad_wp, 0.5),
            Err(RdpError::NonFiniteWaypoint { index: 1 })
        );
    }

    #[test]
    fn handles_empty_single_and_two_points() {
        assert_eq!(simplify_rdp_3d(&[], 1.0).unwrap(), vec![]);
        let one = [RdpWaypoint::new(1.0, 2.0, 3.0)];
        assert_eq!(simplify_rdp_3d(&one, 1.0).unwrap(), one);
        let two = [one[0], RdpWaypoint::new(4.0, 5.0, 6.0)];
        assert_eq!(simplify_rdp_3d(&two, 1.0).unwrap(), two);
    }

    #[test]
    fn simplifies_collinear_3d_line() {
        let pts = [
            RdpWaypoint::new(0.0, 0.0, 0.0),
            RdpWaypoint::new(1.0, 1.0, 1.0),
            RdpWaypoint::new(2.0, 2.0, 2.0),
            RdpWaypoint::new(3.0, 3.0, 3.0),
        ];
        let out = simplify_rdp_3d(&pts, 0.01).unwrap();
        assert_eq!(out, vec![pts[0], pts[3]]);
    }

    #[test]
    fn preserves_sharp_3d_peak_above_epsilon() {
        let pts = [
            RdpWaypoint::new(0.0, 0.0, 0.0),
            RdpWaypoint::new(5.0, 0.0, 2.5),
            RdpWaypoint::new(10.0, 0.0, 0.0),
        ];
        assert_eq!(simplify_rdp_3d(&pts, 1.0).unwrap(), pts);
        assert_eq!(simplify_rdp_3d(&pts, 3.0).unwrap(), vec![pts[0], pts[2]]);
    }
}
