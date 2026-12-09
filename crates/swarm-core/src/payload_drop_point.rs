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
