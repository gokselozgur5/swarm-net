//! Passive RF spectrum waterfall analysis and interference classification.

/// Errors returned by passive spectrum radar operations.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SpectrumRadarError {
    /// Sweep contains no frequency bins.
    EmptySweep,
    /// Sweep frequency or bin width parameters are invalid.
    InvalidFrequencyRange,
    /// Sweep power slice contains NaN or infinite values.
    NonFinitePower,
    /// Radar configuration thresholds or percentiles are invalid.
    InvalidConfig,
    /// Sweep geometry does not match the existing waterfall frames.
    IncompatibleSweep,
}

/// Classification of detected RF interference activity.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum InterferenceClass {
    /// Localized interference spanning narrow bandwidth.
    NarrowbandJammer,
    /// Broadband interference spanning wide bandwidth.
    WidebandJammer,
}

/// Threshold configuration for noise estimation and jammer classification.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RadarConfig {
    pub noise_percentile: f64,
    pub interference_margin_db: f64,
    pub wideband_min_bw_mhz: f64,
}

impl Default for RadarConfig {
    fn default() -> Self {
        Self {
            noise_percentile: 0.25,
            interference_margin_db: 8.0,
            wideband_min_bw_mhz: 5.0,
        }
    }
}
