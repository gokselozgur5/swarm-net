//! GPS spoofing and clock-drift anomaly detector.

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SpoofConfig {
    pub chi2_threshold: f64,
    pub max_velocity_delta_mps: f64,
    pub max_clock_drift_sps: f64,
}

impl Default for SpoofConfig {
    fn default() -> Self {
        Self {
            chi2_threshold: 9.21,
            max_velocity_delta_mps: 15.0,
            max_clock_drift_sps: 0.005,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GpsSample {
    pub pos_innovation_m: [f64; 3],
    pub pos_std_m: f64,
    pub gps_vel_mps: [f64; 3],
    pub ins_vel_mps: [f64; 3],
    pub clock_offset_s: f64,
    pub dt_s: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SpoofStatus {
    Nominal,
    ChiSquaredAnomaly,
    VelocityMismatch,
    ClockDriftAnomaly,
    InvalidInput,
}

pub fn is_valid_sample(s: &GpsSample) -> bool {
    let finite_arr = |a: &[f64; 3]| a.iter().all(|v| v.is_finite());
    finite_arr(&s.pos_innovation_m)
        && finite_arr(&s.gps_vel_mps)
        && finite_arr(&s.ins_vel_mps)
        && s.pos_std_m.is_finite()
        && s.pos_std_m > 0.0
        && s.clock_offset_s.is_finite()
        && s.dt_s.is_finite()
        && s.dt_s > 0.0
}

#[derive(Debug, Clone)]
pub struct GpsSpoofDetector {
    config: SpoofConfig,
    prev_clock_offset_s: Option<f64>,
}

impl GpsSpoofDetector {
    pub fn new(config: SpoofConfig) -> Self {
        Self {
            config,
            prev_clock_offset_s: None,
        }
    }

    pub fn evaluate(&mut self, sample: &GpsSample) -> SpoofStatus {
        if !is_valid_sample(sample) {
            return SpoofStatus::InvalidInput;
        }
        let inv_var = 1.0 / (sample.pos_std_m * sample.pos_std_m);
        let chi2: f64 = sample
            .pos_innovation_m
            .iter()
            .map(|d| d * d * inv_var)
            .sum();
        if chi2 > self.config.chi2_threshold {
            return SpoofStatus::ChiSquaredAnomaly;
        }
        let vel_err_sq: f64 = sample
            .gps_vel_mps
            .iter()
            .zip(sample.ins_vel_mps.iter())
            .map(|(g, i)| (g - i) * (g - i))
            .sum();
        if vel_err_sq.sqrt() > self.config.max_velocity_delta_mps {
            return SpoofStatus::VelocityMismatch;
        }
        if let Some(prev) = self.prev_clock_offset_s {
            let drift = (sample.clock_offset_s - prev).abs() / sample.dt_s;
            if drift > self.config.max_clock_drift_sps {
                self.prev_clock_offset_s = Some(sample.clock_offset_s);
                return SpoofStatus::ClockDriftAnomaly;
            }
        }
        self.prev_clock_offset_s = Some(sample.clock_offset_s);
        SpoofStatus::Nominal
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn nominal() -> GpsSample {
        GpsSample {
            pos_innovation_m: [0.5, -0.4, 0.3],
            pos_std_m: 1.5,
            gps_vel_mps: [10.0, 0.0, 0.0],
            ins_vel_mps: [10.2, -0.1, 0.0],
            clock_offset_s: 0.001,
            dt_s: 1.0,
        }
    }

    #[test]
    fn test_nominal_and_anomalies() {
        let mut det = GpsSpoofDetector::new(SpoofConfig::default());
        assert_eq!(det.evaluate(&nominal()), SpoofStatus::Nominal);

        let mut jump = nominal();
        jump.pos_innovation_m = [10.0, 0.0, 0.0];
        assert_eq!(det.evaluate(&jump), SpoofStatus::ChiSquaredAnomaly);

        let mut vel = nominal();
        vel.gps_vel_mps = [35.0, 0.0, 0.0];
        assert_eq!(det.evaluate(&vel), SpoofStatus::VelocityMismatch);

        let mut drift = nominal();
        drift.clock_offset_s = 0.02;
        assert_eq!(det.evaluate(&drift), SpoofStatus::ClockDriftAnomaly);

        let mut bad = nominal();
        bad.pos_std_m = f64::NAN;
        assert_eq!(det.evaluate(&bad), SpoofStatus::InvalidInput);
    }
}
