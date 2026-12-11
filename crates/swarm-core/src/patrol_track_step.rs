//! Advance a patrol track from the vehicle's current position toward a target.

/// Planar position in meters. The step starts here and does not snap to the origin.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrackPose {
    pub x_m: f64,
    pub y_m: f64,
}

/// Current pose, aim point, speed, and time step for one patrol track update.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrackStepInput {
    pub pose: TrackPose,
    pub target: TrackPose,
    pub speed_mps: f64,
    pub dt_s: f64,
}

/// Pose after the step, distance still to the target, and whether the target was reached.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrackStepOutput {
    pub pose: TrackPose,
    pub remaining_m: f64,
    pub reached: bool,
}

/// Rejects non-finite coordinates and a non-positive time step.
pub fn validate_track_step(inp: &TrackStepInput) -> Result<(), &'static str> {
    if !inp.pose.x_m.is_finite() {
        return Err("pose.x_m must be finite");
    }
    if !inp.pose.y_m.is_finite() {
        return Err("pose.y_m must be finite");
    }
    if !inp.target.x_m.is_finite() {
        return Err("target.x_m must be finite");
    }
    if !inp.target.y_m.is_finite() {
        return Err("target.y_m must be finite");
    }
    if !inp.speed_mps.is_finite() || inp.speed_mps < 0.0 {
        return Err("speed_mps must be finite and >= 0");
    }
    if !inp.dt_s.is_finite() || inp.dt_s <= 0.0 {
        return Err("dt_s must be finite and > 0");
    }
    Ok(())
}

/// Moves from the current pose toward the target by `speed_mps * dt_s` meters.
///
/// The pose is left unchanged when speed is zero. The step stops on the target
/// instead of crossing it. A new target does not move the stored pose by itself.
pub fn step_patrol_track(inp: &TrackStepInput) -> Result<TrackStepOutput, &'static str> {
    validate_track_step(inp)?;
    let dx = inp.target.x_m - inp.pose.x_m;
    let dy = inp.target.y_m - inp.pose.y_m;
    let distance_m = dx.hypot(dy);
    let travel_m = inp.speed_mps * inp.dt_s;
    if distance_m <= travel_m {
        return Ok(TrackStepOutput {
            pose: inp.target,
            remaining_m: 0.0,
            reached: true,
        });
    }
    let scale = travel_m / distance_m;
    let x_m = inp.pose.x_m + dx * scale;
    let y_m = inp.pose.y_m + dy * scale;
    let arrived = x_m == inp.target.x_m && y_m == inp.target.y_m;
    Ok(TrackStepOutput {
        pose: TrackPose { x_m, y_m },
        remaining_m: if arrived { 0.0 } else { distance_m - travel_m },
        reached: arrived,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn inp(x: f64, y: f64, tx: f64, ty: f64, speed: f64, dt: f64) -> TrackStepInput {
        TrackStepInput {
            pose: TrackPose { x_m: x, y_m: y },
            target: TrackPose { x_m: tx, y_m: ty },
            speed_mps: speed,
            dt_s: dt,
        }
    }

    #[test]
    fn walks_halfway_and_keeps_the_start() {
        let out = step_patrol_track(&inp(0.0, 0.0, 10.0, 0.0, 5.0, 1.0)).unwrap();
        assert!((out.pose.x_m - 5.0).abs() < 1e-12);
        assert!(out.pose.y_m.abs() < 1e-12);
        assert!((out.remaining_m - 5.0).abs() < 1e-12);
        assert!(!out.reached);
    }

    #[test]
    fn stops_on_the_target_without_overshoot() {
        let out = step_patrol_track(&inp(8.0, 0.0, 10.0, 0.0, 5.0, 1.0)).unwrap();
        assert!((out.pose.x_m - 10.0).abs() < 1e-12);
        assert_eq!(out.remaining_m, 0.0);
        assert!(out.reached);
    }

    #[test]
    fn an_exact_station_keeps_no_residual_distance() {
        let out = step_patrol_track(&inp(16.0, 0.0, 16.5, 0.0, 0.5 / 1.9, 1.9)).unwrap();
        assert_eq!(out.pose.x_m, 16.5);
        assert_eq!(out.pose.y_m, 0.0);
        assert_eq!(out.remaining_m, 0.0);
        assert!(out.reached);
    }

    #[test]
    fn a_shorter_step_keeps_its_pose_and_a_positive_remaining() {
        let out = step_patrol_track(&inp(16.0, 0.0, 16.5, 0.0, 0.5 / 1.9, 1.0)).unwrap();
        assert_eq!(out.pose.x_m, 16.263157894736842);
        assert_eq!(out.pose.y_m, 0.0);
        assert_ne!(out.pose.x_m, 16.5);
        assert!(out.remaining_m > 0.0);
        assert!(!out.reached);
    }

    #[test]
    fn zero_speed_holds_a_nonzero_pose() {
        let out = step_patrol_track(&inp(1.0, -2.0, 1.0, 4.0, 0.0, 1.0)).unwrap();
        assert!((out.pose.x_m - 1.0).abs() < 1e-12);
        assert!((out.pose.y_m + 2.0).abs() < 1e-12);
        assert!((out.remaining_m - 6.0).abs() < 1e-12);
        assert!(!out.reached);
    }

    #[test]
    fn rejects_non_finite_and_bad_step() {
        let mut bad = inp(f64::NAN, 0.0, 1.0, 0.0, 1.0, 1.0);
        assert_eq!(step_patrol_track(&bad), Err("pose.x_m must be finite"));
        bad = inp(0.0, 0.0, 1.0, 0.0, -0.1, 1.0);
        assert_eq!(
            step_patrol_track(&bad),
            Err("speed_mps must be finite and >= 0")
        );
        bad = inp(0.0, 0.0, 1.0, 0.0, 1.0, 0.0);
        assert_eq!(step_patrol_track(&bad), Err("dt_s must be finite and > 0"));
    }
}
