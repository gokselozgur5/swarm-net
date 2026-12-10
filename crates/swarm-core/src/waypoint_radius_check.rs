//! 3D cylindrical/spherical waypoint acceptance-radius checker.

/// Geometry mode for waypoint acceptance checks.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RadiusMode {
    Spherical,
    Cylindrical,
}

/// Configuration for waypoint acceptance-radius and dwell-hold checks.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WaypointRadiusConfig {
    pub mode: RadiusMode,
    pub horizontal_radius_m: f64,
    pub vertical_radius_m: f64,
    pub dwell_time_s: f64,
}

/// Validation errors for [`WaypointRadiusConfig`] and inputs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WaypointRadiusError {
    InvalidRadius,
    NegativeDwellTime,
    NonFiniteInput,
}

impl WaypointRadiusConfig {
    /// Validate configuration parameters.
    pub fn validate(&self) -> Result<(), WaypointRadiusError> {
        if !self.horizontal_radius_m.is_finite()
            || !self.vertical_radius_m.is_finite()
            || self.horizontal_radius_m <= 0.0
            || self.vertical_radius_m <= 0.0
        {
            return Err(WaypointRadiusError::InvalidRadius);
        }
        if !self.dwell_time_s.is_finite() || self.dwell_time_s < 0.0 {
            return Err(WaypointRadiusError::NegativeDwellTime);
        }
        Ok(())
    }
}

/// Output status of a waypoint radius check step.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WaypointStatus {
    Approaching,
    Dwelling,
    Reached,
    Overshot,
}

/// Stateful checker for 3D waypoint acceptance, dwell hold, and pass-through.
#[derive(Debug, Clone)]
pub struct WaypointRadiusChecker {
    config: WaypointRadiusConfig,
    dwell_elapsed_s: f64,
    prev_pos: Option<[f64; 3]>,
}

impl WaypointRadiusChecker {
    pub fn new(config: WaypointRadiusConfig) -> Result<Self, WaypointRadiusError> {
        config.validate()?;
        Ok(Self {
            config,
            dwell_elapsed_s: 0.0,
            prev_pos: None,
        })
    }

    pub fn update(
        &mut self,
        pos: [f64; 3],
        target: [f64; 3],
        prev_wp: Option<[f64; 3]>,
        dt_s: f64,
    ) -> Result<WaypointStatus, WaypointRadiusError> {
        if !dt_s.is_finite() || dt_s < 0.0 || pos.iter().chain(&target).any(|v| !v.is_finite()) {
            return Err(WaypointRadiusError::NonFiniteInput);
        }
        let inside = self.is_inside(pos, target);
        if inside {
            self.dwell_elapsed_s += dt_s;
            self.prev_pos = Some(pos);
            return Ok(if self.dwell_elapsed_s >= self.config.dwell_time_s {
                WaypointStatus::Reached
            } else {
                WaypointStatus::Dwelling
            });
        }
        self.dwell_elapsed_s = 0.0;
        let overshot = self.check_overshoot(pos, target, prev_wp);
        self.prev_pos = Some(pos);
        Ok(if overshot {
            WaypointStatus::Overshot
        } else {
            WaypointStatus::Approaching
        })
    }

    fn is_inside(&self, pos: [f64; 3], target: [f64; 3]) -> bool {
        let (dx, dy, dz) = (pos[0] - target[0], pos[1] - target[1], pos[2] - target[2]);
        let horiz = (dx * dx + dy * dy).sqrt();
        match self.config.mode {
            RadiusMode::Cylindrical => {
                horiz <= self.config.horizontal_radius_m
                    && dz.abs() <= self.config.vertical_radius_m
            }
            RadiusMode::Spherical => {
                (dx * dx + dy * dy + dz * dz).sqrt() <= self.config.horizontal_radius_m
            }
        }
    }

    fn check_overshoot(&self, pos: [f64; 3], target: [f64; 3], prev_wp: Option<[f64; 3]>) -> bool {
        let Some(origin) = prev_wp.or(self.prev_pos) else {
            return false;
        };
        let seg = [
            target[0] - origin[0],
            target[1] - origin[1],
            target[2] - origin[2],
        ];
        let to_pos = [pos[0] - target[0], pos[1] - target[1], pos[2] - target[2]];
        (seg[0] * to_pos[0] + seg[1] * to_pos[1] + seg[2] * to_pos[2]) > 0.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_invalid_config() {
        let bad = WaypointRadiusConfig {
            mode: RadiusMode::Spherical,
            horizontal_radius_m: 0.0,
            vertical_radius_m: 2.0,
            dwell_time_s: 1.0,
        };
        assert_eq!(bad.validate(), Err(WaypointRadiusError::InvalidRadius));
        let neg_dwell = WaypointRadiusConfig {
            mode: RadiusMode::Cylindrical,
            horizontal_radius_m: 5.0,
            vertical_radius_m: 2.0,
            dwell_time_s: -0.1,
        };
        assert_eq!(
            neg_dwell.validate(),
            Err(WaypointRadiusError::NegativeDwellTime)
        );
    }

    #[test]
    fn cylindrical_dwell_and_spherical_reach() {
        let cfg = WaypointRadiusConfig {
            mode: RadiusMode::Cylindrical,
            horizontal_radius_m: 5.0,
            vertical_radius_m: 2.0,
            dwell_time_s: 2.0,
        };
        let mut chk = WaypointRadiusChecker::new(cfg).unwrap();
        assert_eq!(
            chk.update([10.0, 0.0, 0.0], [0.0, 0.0, 0.0], None, 1.0)
                .unwrap(),
            WaypointStatus::Approaching
        );
        assert_eq!(
            chk.update([1.0, 1.0, 1.5], [0.0, 0.0, 0.0], None, 1.0)
                .unwrap(),
            WaypointStatus::Dwelling
        );
        assert_eq!(
            chk.update([1.0, 1.0, 1.5], [0.0, 0.0, 0.0], None, 1.0)
                .unwrap(),
            WaypointStatus::Reached
        );
    }

    #[test]
    fn detects_passthrough_overshoot() {
        let cfg = WaypointRadiusConfig {
            mode: RadiusMode::Spherical,
            horizontal_radius_m: 2.0,
            vertical_radius_m: 2.0,
            dwell_time_s: 0.0,
        };
        let mut chk = WaypointRadiusChecker::new(cfg).unwrap();
        assert_eq!(
            chk.update(
                [15.0, 0.0, 0.0],
                [10.0, 0.0, 0.0],
                Some([0.0, 0.0, 0.0]),
                0.5
            )
            .unwrap(),
            WaypointStatus::Overshot
        );
    }
}
