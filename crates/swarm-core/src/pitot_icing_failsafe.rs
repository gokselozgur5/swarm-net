//! Pitot-tube icing/blockage detector and GPS-wind synthetic airspeed failsafe.

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PitotStatus {
    Healthy,
    SuspectedIcing,
    BlockedFallback,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PitotFailsafeConfig {
    pub residual_threshold_mps: f64,
    pub trigger_count: usize,
    pub recovery_count: usize,
    pub min_airspeed_mps: f64,
}

impl Default for PitotFailsafeConfig {
    fn default() -> Self {
        Self {
            residual_threshold_mps: 4.0,
            trigger_count: 3,
            recovery_count: 5,
            min_airspeed_mps: 5.0,
        }
    }
}

impl PitotFailsafeConfig {
    pub fn validate(&self) -> Result<(), &'static str> {
        if !self.residual_threshold_mps.is_finite() || self.residual_threshold_mps <= 0.0 {
            return Err("residual_threshold_mps must be finite and positive");
        }
        if !self.min_airspeed_mps.is_finite() || self.min_airspeed_mps < 0.0 {
            return Err("min_airspeed_mps must be finite and non-negative");
        }
        if self.trigger_count == 0 || self.recovery_count == 0 {
            return Err("trigger_count and recovery_count must be positive");
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PitotFailsafeOutput {
    pub airspeed_mps: f64,
    pub synthetic_airspeed_mps: f64,
    pub residual_mps: f64,
    pub status: PitotStatus,
    pub using_fallback: bool,
}

#[derive(Debug, Clone)]
pub struct PitotIcingFailsafe {
    config: PitotFailsafeConfig,
    status: PitotStatus,
    anomaly_streak: usize,
    healthy_streak: usize,
}

impl PitotIcingFailsafe {
    pub fn new(config: PitotFailsafeConfig) -> Result<Self, &'static str> {
        config.validate()?;
        Ok(Self {
            config,
            status: PitotStatus::Healthy,
            anomaly_streak: 0,
            healthy_streak: 0,
        })
    }

    pub fn synthetic_airspeed(gps_vel: [f64; 2], wind_vel: [f64; 2]) -> Result<f64, &'static str> {
        if !gps_vel.iter().chain(wind_vel.iter()).all(|v| v.is_finite()) {
            return Err("velocity components must be finite");
        }
        Ok((gps_vel[0] - wind_vel[0]).hypot(gps_vel[1] - wind_vel[1]))
    }

    pub fn update(
        &mut self,
        pitot_ias_mps: f64,
        gps_vel: [f64; 2],
        wind_vel: [f64; 2],
    ) -> Result<PitotFailsafeOutput, &'static str> {
        if !pitot_ias_mps.is_finite() || pitot_ias_mps < 0.0 {
            return Err("pitot_ias_mps must be finite and non-negative");
        }
        let synth = Self::synthetic_airspeed(gps_vel, wind_vel)?;
        let residual = (pitot_ias_mps - synth).abs();
        let anomalous =
            synth >= self.config.min_airspeed_mps && residual > self.config.residual_threshold_mps;
        if anomalous {
            self.anomaly_streak += 1;
            self.healthy_streak = 0;
            self.status = if self.anomaly_streak >= self.config.trigger_count {
                PitotStatus::BlockedFallback
            } else if self.status == PitotStatus::Healthy {
                PitotStatus::SuspectedIcing
            } else {
                self.status
            };
        } else {
            self.anomaly_streak = 0;
            self.healthy_streak += 1;
            if (self.status == PitotStatus::BlockedFallback
                && self.healthy_streak >= self.config.recovery_count)
                || self.status == PitotStatus::SuspectedIcing
            {
                self.status = PitotStatus::Healthy;
            }
        }
        let using_fallback = self.status == PitotStatus::BlockedFallback;
        let airspeed_mps = if using_fallback { synth } else { pitot_ias_mps };
        Ok(PitotFailsafeOutput {
            airspeed_mps,
            synthetic_airspeed_mps: synth,
            residual_mps: residual,
            status: self.status,
            using_fallback,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_invalid_config_and_inputs() {
        let bad = PitotFailsafeConfig {
            residual_threshold_mps: -1.0,
            ..Default::default()
        };
        assert!(PitotIcingFailsafe::new(bad).is_err());
        let mut fs = PitotIcingFailsafe::new(PitotFailsafeConfig::default()).unwrap();
        assert!(fs.update(f64::NAN, [10.0, 0.0], [0.0, 0.0]).is_err());
        assert!(fs.update(-0.5, [10.0, 0.0], [0.0, 0.0]).is_err());
        assert!(fs.update(10.0, [f64::INFINITY, 0.0], [0.0, 0.0]).is_err());
    }

    #[test]
    fn detects_icing_switches_to_fallback_and_recovers() {
        let cfg = PitotFailsafeConfig {
            residual_threshold_mps: 3.0,
            trigger_count: 2,
            recovery_count: 2,
            min_airspeed_mps: 5.0,
        };
        let mut fs = PitotIcingFailsafe::new(cfg).unwrap();
        let ok = fs.update(14.5, [15.0, 0.0], [0.0, 0.0]).unwrap();
        assert_eq!(ok.status, PitotStatus::Healthy);
        assert!(!ok.using_fallback);

        let s1 = fs.update(2.0, [15.0, 0.0], [0.0, 0.0]).unwrap();
        assert_eq!(s1.status, PitotStatus::SuspectedIcing);
        let s2 = fs.update(2.0, [15.0, 0.0], [0.0, 0.0]).unwrap();
        assert_eq!(s2.status, PitotStatus::BlockedFallback);
        assert!(s2.using_fallback);
        assert!((s2.airspeed_mps - 15.0).abs() < 1e-9);

        assert_eq!(
            fs.update(15.0, [15.0, 0.0], [0.0, 0.0]).unwrap().status,
            PitotStatus::BlockedFallback
        );
        let rec = fs.update(15.0, [15.0, 0.0], [0.0, 0.0]).unwrap();
        assert_eq!(rec.status, PitotStatus::Healthy);
        assert!(!rec.using_fallback);
    }
}
