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
