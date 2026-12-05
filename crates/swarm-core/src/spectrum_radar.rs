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

/// Single timestamped RF spectrum sweep frame across uniform frequency bins.
#[derive(Debug, Clone, PartialEq)]
pub struct SpectrumSweep {
    pub timestamp_s: f64,
    pub start_freq_mhz: f64,
    pub bin_width_mhz: f64,
    pub powers_dbm: Vec<f64>,
}

impl SpectrumSweep {
    /// Creates a validated spectrum sweep frame.
    pub fn new(
        timestamp_s: f64,
        start_freq_mhz: f64,
        bin_width_mhz: f64,
        powers_dbm: Vec<f64>,
    ) -> Result<Self, SpectrumRadarError> {
        if powers_dbm.is_empty() {
            return Err(SpectrumRadarError::EmptySweep);
        }
        if !timestamp_s.is_finite()
            || !start_freq_mhz.is_finite()
            || !bin_width_mhz.is_finite()
            || start_freq_mhz <= 0.0
            || bin_width_mhz <= 0.0
        {
            return Err(SpectrumRadarError::InvalidFrequencyRange);
        }
        if powers_dbm.iter().any(|p| !p.is_finite()) {
            return Err(SpectrumRadarError::NonFinitePower);
        }
        Ok(Self { timestamp_s, start_freq_mhz, bin_width_mhz, powers_dbm })
    }

    /// Returns the center frequency in MHz for the given bin index.
    pub fn bin_center_freq_mhz(&self, bin_idx: usize) -> f64 {
        self.start_freq_mhz + (bin_idx as f64 + 0.5) * self.bin_width_mhz
    }
}
