//! Three-phase Return-to-Launch (RTL) climb, cruise, and descent planner.

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RtlPhase {
    Climb,
    CruiseHome,
    Descend,
    Landed,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RtlConfig {
    pub rtl_alt_m: f64,
    pub terrain_floor_m: f64,
    pub climb_rate_mps: f64,
    pub cruise_speed_mps: f64,
    pub descent_rate_mps: f64,
    pub arrival_radius_m: f64,
    pub landing_alt_m: f64,
}

impl RtlConfig {
    pub fn validate(&self) -> Result<(), &'static str> {
        let finite = [
            self.rtl_alt_m,
            self.terrain_floor_m,
            self.climb_rate_mps,
            self.cruise_speed_mps,
            self.descent_rate_mps,
            self.arrival_radius_m,
            self.landing_alt_m,
        ];
        if finite.iter().any(|v| !v.is_finite()) {
            return Err("all RTL config parameters must be finite");
        }
        if self.climb_rate_mps <= 0.0
            || self.cruise_speed_mps <= 0.0
            || self.descent_rate_mps <= 0.0
        {
            return Err("climb, cruise, and descent speeds must be positive");
        }
        if self.terrain_floor_m < 0.0 || self.arrival_radius_m <= 0.0 {
            return Err("terrain floor must be non-negative and arrival radius positive");
        }
        Ok(())
    }

    pub fn safe_cruise_alt(&self) -> f64 {
        self.rtl_alt_m.max(self.terrain_floor_m)
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RtlCommand {
    pub phase: RtlPhase,
    pub target_alt_m: f64,
    pub target_groundspeed_mps: f64,
    pub target_climbrate_mps: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RtlPlanner {
    pub config: RtlConfig,
    pub phase: RtlPhase,
}

impl RtlPlanner {
    pub fn new(config: RtlConfig) -> Result<Self, &'static str> {
        config.validate()?;
        Ok(Self {
            config,
            phase: RtlPhase::Climb,
        })
    }

    pub fn step(&mut self, alt_m: f64, dist_to_home_m: f64) -> Result<RtlCommand, &'static str> {
        if !alt_m.is_finite() || !dist_to_home_m.is_finite() || dist_to_home_m < 0.0 {
            return Err("altitude and distance must be finite and distance non-negative");
        }
        let safe_alt = self.config.safe_cruise_alt();
        self.phase = match self.phase {
            RtlPhase::Climb if alt_m >= safe_alt - 0.5 => RtlPhase::CruiseHome,
            RtlPhase::CruiseHome if dist_to_home_m <= self.config.arrival_radius_m => {
                RtlPhase::Descend
            }
            RtlPhase::Descend if alt_m <= self.config.landing_alt_m + 0.2 => RtlPhase::Landed,
            other => other,
        };
        let cmd = match self.phase {
            RtlPhase::Climb => RtlCommand {
                phase: RtlPhase::Climb,
                target_alt_m: safe_alt,
                target_groundspeed_mps: 0.0,
                target_climbrate_mps: self.config.climb_rate_mps,
            },
            RtlPhase::CruiseHome => RtlCommand {
                phase: RtlPhase::CruiseHome,
                target_alt_m: safe_alt,
                target_groundspeed_mps: self.config.cruise_speed_mps,
                target_climbrate_mps: 0.0,
            },
            RtlPhase::Descend => RtlCommand {
                phase: RtlPhase::Descend,
                target_alt_m: self.config.landing_alt_m,
                target_groundspeed_mps: 0.0,
                target_climbrate_mps: -self.config.descent_rate_mps,
            },
            RtlPhase::Landed => RtlCommand {
                phase: RtlPhase::Landed,
                target_alt_m: self.config.landing_alt_m,
                target_groundspeed_mps: 0.0,
                target_climbrate_mps: 0.0,
            },
        };
        Ok(cmd)
    }

    pub fn estimate_eta_s(&self, alt_m: f64, dist_to_home_m: f64) -> Result<f64, &'static str> {
        if !alt_m.is_finite() || !dist_to_home_m.is_finite() || dist_to_home_m < 0.0 {
            return Err("altitude and distance must be finite and distance non-negative");
        }
        let safe_alt = self.config.safe_cruise_alt();
        let climb_t = match self.phase {
            RtlPhase::Climb => ((safe_alt - alt_m).max(0.0)) / self.config.climb_rate_mps,
            _ => 0.0,
        };
        let cruise_t = match self.phase {
            RtlPhase::Climb | RtlPhase::CruiseHome => {
                ((dist_to_home_m - self.config.arrival_radius_m).max(0.0))
                    / self.config.cruise_speed_mps
            }
            _ => 0.0,
        };
        let descent_start = match self.phase {
            RtlPhase::Climb | RtlPhase::CruiseHome => safe_alt,
            RtlPhase::Descend => alt_m,
            RtlPhase::Landed => self.config.landing_alt_m,
        };
        let descend_t =
            ((descent_start - self.config.landing_alt_m).max(0.0)) / self.config.descent_rate_mps;
        Ok(climb_t + cruise_t + descend_t)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn base_cfg() -> RtlConfig {
        RtlConfig {
            rtl_alt_m: 40.0,
            terrain_floor_m: 50.0,
            climb_rate_mps: 2.0,
            cruise_speed_mps: 10.0,
            descent_rate_mps: 1.0,
            arrival_radius_m: 5.0,
            landing_alt_m: 0.0,
        }
    }

    #[test]
    fn rejects_invalid_config() {
        let mut cfg = base_cfg();
        cfg.climb_rate_mps = 0.0;
        assert!(RtlPlanner::new(cfg).is_err());
        cfg.climb_rate_mps = f64::NAN;
        assert!(RtlPlanner::new(cfg).is_err());
    }

    #[test]
    fn transitions_through_all_phases_with_terrain_floor() {
        let mut planner = RtlPlanner::new(base_cfg()).unwrap();
        let c1 = planner.step(20.0, 105.0).unwrap();
        assert_eq!(c1.phase, RtlPhase::Climb);
        assert_eq!(c1.target_alt_m, 50.0);

        let c2 = planner.step(50.0, 105.0).unwrap();
        assert_eq!(c2.phase, RtlPhase::CruiseHome);
        assert_eq!(c2.target_groundspeed_mps, 10.0);

        let c3 = planner.step(50.0, 4.0).unwrap();
        assert_eq!(c3.phase, RtlPhase::Descend);
        assert_eq!(c3.target_climbrate_mps, -1.0);

        let c4 = planner.step(0.1, 1.0).unwrap();
        assert_eq!(c4.phase, RtlPhase::Landed);
        assert_eq!(c4.target_climbrate_mps, 0.0);
    }

    #[test]
    fn computes_eta_from_climb_phase() {
        let planner = RtlPlanner::new(base_cfg()).unwrap();
        let eta = planner.estimate_eta_s(30.0, 105.0).unwrap();
        assert!((eta - 70.0).abs() < 1e-6);
    }
}
