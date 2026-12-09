//! Ballistic UAV payload release lead-distance and wind-drift solver.

/// Errors returned by payload drop point validation and solving.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DropError {
    NonFiniteInput,
    NonPositiveAltitude,
    NonPositiveGravity,
    NegativeDrag,
}

/// Physical configuration for ballistic drop calculation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DropConfig {
    pub gravity_mps2: f64,
    pub linear_drag_per_s: f64,
}

impl Default for DropConfig {
    fn default() -> Self {
        Self {
            gravity_mps2: 9.80665,
            linear_drag_per_s: 0.0,
        }
    }
}

impl DropConfig {
    /// Validate gravity and drag coefficients.
    pub fn validate(&self) -> Result<(), DropError> {
        if !self.gravity_mps2.is_finite() || !self.linear_drag_per_s.is_finite() {
            return Err(DropError::NonFiniteInput);
        }
        if self.gravity_mps2 <= 0.0 {
            return Err(DropError::NonPositiveGravity);
        }
        if self.linear_drag_per_s < 0.0 {
            return Err(DropError::NegativeDrag);
        }
        Ok(())
    }
}

/// Instantaneous UAV kinematics, wind vector, and release altitude.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DropState {
    pub uav_pos_m: [f64; 2],
    pub uav_vel_mps: [f64; 2],
    pub wind_vel_mps: [f64; 2],
    pub altitude_m: f64,
}

impl DropState {
    /// Validate that all state fields are finite and altitude is positive.
    pub fn validate(&self) -> Result<(), DropError> {
        let all_finite = self.uav_pos_m.iter().all(|v| v.is_finite())
            && self.uav_vel_mps.iter().all(|v| v.is_finite())
            && self.wind_vel_mps.iter().all(|v| v.is_finite())
            && self.altitude_m.is_finite();
        if !all_finite {
            return Err(DropError::NonFiniteInput);
        }
        if self.altitude_m <= 0.0 {
            return Err(DropError::NonPositiveAltitude);
        }
        Ok(())
    }
}

/// Computed ballistic drop solution.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DropSolution {
    pub time_of_fall_s: f64,
    pub impact_point_m: [f64; 2],
    pub lead_distance_m: [f64; 2],
    pub release_point_m: [f64; 2],
}

/// Compute time-of-fall from `altitude_m` under gravity and linear drag.
pub fn compute_time_of_fall(altitude_m: f64, gravity_mps2: f64, drag: f64) -> f64 {
    let t_vac = (2.0 * altitude_m / gravity_mps2).sqrt();
    if drag <= 1e-12 {
        return t_vac;
    }
    let mut t = t_vac;
    for _ in 0..16 {
        let exp_kt = (-drag * t).exp();
        let z = altitude_m - (gravity_mps2 / drag) * t
            + (gravity_mps2 / (drag * drag)) * (1.0 - exp_kt);
        let dz_dt = -(gravity_mps2 / drag) * (1.0 - exp_kt);
        if dz_dt.abs() < 1e-12 || z.abs() < 1e-12 {
            break;
        }
        t = (t - z / dz_dt).max(0.0);
    }
    t
}

/// Solve ballistic time-of-fall, wind-drift impact point, and optimal release point.
pub fn solve_drop_point(
    state: &DropState,
    target_m: [f64; 2],
    config: &DropConfig,
) -> Result<DropSolution, DropError> {
    config.validate()?;
    state.validate()?;
    if !target_m[0].is_finite() || !target_m[1].is_finite() {
        return Err(DropError::NonFiniteInput);
    }
    let t = compute_time_of_fall(
        state.altitude_m,
        config.gravity_mps2,
        config.linear_drag_per_s,
    );
    let k = config.linear_drag_per_s;
    let eff_t = if k <= 1e-12 {
        t
    } else {
        (1.0 - (-k * t).exp()) / k
    };
    let dx = state.wind_vel_mps[0] * t + (state.uav_vel_mps[0] - state.wind_vel_mps[0]) * eff_t;
    let dy = state.wind_vel_mps[1] * t + (state.uav_vel_mps[1] - state.wind_vel_mps[1]) * eff_t;
    Ok(DropSolution {
        time_of_fall_s: t,
        impact_point_m: [state.uav_pos_m[0] + dx, state.uav_pos_m[1] + dy],
        lead_distance_m: [dx, dy],
        release_point_m: [target_m[0] - dx, target_m[1] - dy],
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn vacuum_drop_matches_analytic_kinematics() {
        let cfg = DropConfig {
            gravity_mps2: 9.8,
            linear_drag_per_s: 0.0,
        };
        let st = DropState {
            uav_pos_m: [0.0, 0.0],
            uav_vel_mps: [20.0, 0.0],
            wind_vel_mps: [5.0, -2.0],
            altitude_m: 19.6,
        };
        let sol = solve_drop_point(&st, [100.0, 0.0], &cfg).unwrap();
        assert!((sol.time_of_fall_s - 2.0).abs() < 1e-9);
        assert!((sol.lead_distance_m[0] - 40.0).abs() < 1e-9);
        assert!((sol.release_point_m[0] - 60.0).abs() < 1e-9);
    }

    #[test]
    fn linear_drag_increases_fall_time_and_wind_drift() {
        let cfg = DropConfig {
            gravity_mps2: 9.80665,
            linear_drag_per_s: 0.2,
        };
        let st = DropState {
            uav_pos_m: [10.0, 20.0],
            uav_vel_mps: [15.0, 0.0],
            wind_vel_mps: [0.0, 5.0],
            altitude_m: 50.0,
        };
        let sol = solve_drop_point(&st, [50.0, 50.0], &cfg).unwrap();
        let t_vac = (2.0 * 50.0 / 9.80665_f64).sqrt();
        assert!(sol.time_of_fall_s > t_vac);
        assert!(sol.impact_point_m[1] > 20.0);
    }

    #[test]
    fn rejects_invalid_inputs() {
        let cfg = DropConfig::default();
        let mut st = DropState {
            uav_pos_m: [0.0, 0.0],
            uav_vel_mps: [10.0, 0.0],
            wind_vel_mps: [0.0, 0.0],
            altitude_m: 0.0,
        };
        assert_eq!(
            solve_drop_point(&st, [0.0, 0.0], &cfg),
            Err(DropError::NonPositiveAltitude)
        );
        st.altitude_m = f64::NAN;
        assert_eq!(
            solve_drop_point(&st, [0.0, 0.0], &cfg),
            Err(DropError::NonFiniteInput)
        );
        st.altitude_m = 10.0;
        let bad_cfg = DropConfig {
            gravity_mps2: 0.0,
            linear_drag_per_s: 0.0,
        };
        assert_eq!(
            solve_drop_point(&st, [0.0, 0.0], &bad_cfg),
            Err(DropError::NonPositiveGravity)
        );
    }
}
