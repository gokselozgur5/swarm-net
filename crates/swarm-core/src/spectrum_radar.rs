//! Passive RF spectrum waterfall analysis and interference classification.

use std::collections::VecDeque;

use crate::spectrum::SpectrumChannel;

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

impl RadarConfig {
    /// Validates radar configuration thresholds and quantile bounds.
    pub fn validate(&self) -> Result<(), SpectrumRadarError> {
        if !(0.0..=1.0).contains(&self.noise_percentile)
            || !self.interference_margin_db.is_finite()
            || self.interference_margin_db <= 0.0
            || !self.wideband_min_bw_mhz.is_finite()
            || self.wideband_min_bw_mhz <= 0.0
        {
            return Err(SpectrumRadarError::InvalidConfig);
        }
        Ok(())
    }
}

/// Estimates the RF noise floor in dBm at the requested percentile.
pub fn estimate_noise_floor_dbm(
    powers_dbm: &[f64],
    percentile: f64,
) -> Result<f64, SpectrumRadarError> {
    if powers_dbm.is_empty() {
        return Err(SpectrumRadarError::EmptySweep);
    }
    if !(0.0..=1.0).contains(&percentile) {
        return Err(SpectrumRadarError::InvalidConfig);
    }
    if powers_dbm.iter().any(|p| !p.is_finite()) {
        return Err(SpectrumRadarError::NonFinitePower);
    }
    let mut sorted = powers_dbm.to_vec();
    sorted.sort_by(|a, b| a.total_cmp(b));
    let pos = percentile * (sorted.len() - 1) as f64;
    let lo = pos.floor() as usize;
    let hi = pos.ceil() as usize;
    let frac = pos - lo as f64;
    Ok(sorted[lo] + frac * (sorted[hi] - sorted[lo]))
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
        Ok(Self {
            timestamp_s,
            start_freq_mhz,
            bin_width_mhz,
            powers_dbm,
        })
    }

    /// Returns the center frequency in MHz for the given bin index.
    pub fn bin_center_freq_mhz(&self, bin_idx: usize) -> f64 {
        self.start_freq_mhz + (bin_idx as f64 + 0.5) * self.bin_width_mhz
    }
}

/// Bounded sliding-window RF spectrum waterfall tracker.
#[derive(Debug, Clone, PartialEq)]
pub struct SpectrumWaterfall {
    max_sweeps: usize,
    sweeps: VecDeque<SpectrumSweep>,
}

impl SpectrumWaterfall {
    /// Creates a waterfall tracker retaining up to `max_sweeps` frames.
    pub fn new(max_sweeps: usize) -> Result<Self, SpectrumRadarError> {
        if max_sweeps == 0 {
            return Err(SpectrumRadarError::InvalidConfig);
        }
        Ok(Self {
            max_sweeps,
            sweeps: VecDeque::with_capacity(max_sweeps),
        })
    }

    /// Appends a validated sweep frame if its frequency grid matches.
    pub fn push_sweep(&mut self, sweep: SpectrumSweep) -> Result<(), SpectrumRadarError> {
        if let Some(first) = self.sweeps.front() {
            if first.powers_dbm.len() != sweep.powers_dbm.len()
                || (first.start_freq_mhz - sweep.start_freq_mhz).abs() > 1e-9
                || (first.bin_width_mhz - sweep.bin_width_mhz).abs() > 1e-9
            {
                return Err(SpectrumRadarError::IncompatibleSweep);
            }
        }
        if self.sweeps.len() == self.max_sweeps {
            self.sweeps.pop_front();
        }
        self.sweeps.push_back(sweep);
        Ok(())
    }

    /// Returns the number of sweeps currently stored in the waterfall.
    pub fn len(&self) -> usize {
        self.sweeps.len()
    }

    /// Returns true if no sweeps have been recorded.
    pub fn is_empty(&self) -> bool {
        self.sweeps.is_empty()
    }

    /// Computes the per-bin temporal mean sweep across all stored frames.
    pub fn mean_sweep(&self) -> Result<SpectrumSweep, SpectrumRadarError> {
        let last = self.sweeps.back().ok_or(SpectrumRadarError::EmptySweep)?;
        let n_bins = last.powers_dbm.len();
        let count = self.sweeps.len() as f64;
        let mut mean_powers = vec![0.0; n_bins];
        for frame in &self.sweeps {
            for (acc, &pwr) in mean_powers.iter_mut().zip(&frame.powers_dbm) {
                *acc += pwr;
            }
        }
        for acc in &mut mean_powers {
            *acc /= count;
        }
        SpectrumSweep::new(
            last.timestamp_s,
            last.start_freq_mhz,
            last.bin_width_mhz,
            mean_powers,
        )
    }

    /// Estimates the aggregate waterfall noise floor in dBm.
    pub fn noise_floor_dbm(&self, percentile: f64) -> Result<f64, SpectrumRadarError> {
        let mean = self.mean_sweep()?;
        estimate_noise_floor_dbm(&mean.powers_dbm, percentile)
    }
}

/// Detected contiguous interference region in a spectrum sweep.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct InterferenceEvent {
    pub class: InterferenceClass,
    pub center_freq_mhz: f64,
    pub bandwidth_mhz: f64,
    pub peak_power_dbm: f64,
    pub excess_db: f64,
}

fn build_interference_event(
    sweep: &SpectrumSweep,
    floor_dbm: f64,
    start: usize,
    end: usize,
    peak_power_dbm: f64,
    config: &RadarConfig,
) -> InterferenceEvent {
    let bandwidth_mhz = (end - start) as f64 * sweep.bin_width_mhz;
    let center_freq_mhz = sweep.start_freq_mhz + ((start + end) as f64 * 0.5) * sweep.bin_width_mhz;
    let class = if bandwidth_mhz >= config.wideband_min_bw_mhz {
        InterferenceClass::WidebandJammer
    } else {
        InterferenceClass::NarrowbandJammer
    };
    let excess_db = peak_power_dbm - floor_dbm;
    InterferenceEvent {
        class,
        center_freq_mhz,
        bandwidth_mhz,
        peak_power_dbm,
        excess_db,
    }
}

/// Classifies contiguous narrowband and wideband interference in a sweep.
pub fn classify_interference(
    sweep: &SpectrumSweep,
    config: &RadarConfig,
) -> Result<Vec<InterferenceEvent>, SpectrumRadarError> {
    config.validate()?;
    let floor_dbm = estimate_noise_floor_dbm(&sweep.powers_dbm, config.noise_percentile)?;
    let threshold = floor_dbm + config.interference_margin_db;
    let mut events = Vec::new();
    let mut active: Option<(usize, f64)> = None;
    for (idx, &pwr) in sweep.powers_dbm.iter().enumerate() {
        if pwr >= threshold {
            active = Some(match active {
                Some((start, peak)) => (start, peak.max(pwr)),
                None => (idx, pwr),
            });
        } else if let Some((start, peak)) = active.take() {
            events.push(build_interference_event(
                sweep, floor_dbm, start, idx, peak, config,
            ));
        }
    }
    if let Some((start, peak)) = active {
        let end = sweep.powers_dbm.len();
        events.push(build_interference_event(
            sweep, floor_dbm, start, end, peak, config,
        ));
    }
    Ok(events)
}

/// Cleanliness score and power statistics for a candidate RF channel.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ChannelScore {
    pub channel_id: u16,
    pub center_freq_mhz: f64,
    pub noise_floor_dbm: f64,
    pub peak_power_dbm: f64,
    pub mean_power_dbm: f64,
    pub score: f64,
    pub is_clean: bool,
}

/// Scores a single candidate RF channel against a sweep and noise floor.
pub fn score_channel(
    sweep: &SpectrumSweep,
    channel: &SpectrumChannel,
    floor_dbm: f64,
    config: &RadarConfig,
) -> Result<ChannelScore, SpectrumRadarError> {
    if !floor_dbm.is_finite() {
        return Err(SpectrumRadarError::NonFinitePower);
    }
    let half_bw = channel.bandwidth_mhz * 0.5;
    let ch_start = channel.center_freq_mhz - half_bw;
    let ch_end = channel.center_freq_mhz + half_bw;
    let mut sum = 0.0;
    let mut peak = f64::NEG_INFINITY;
    let mut count = 0usize;
    for (idx, &pwr) in sweep.powers_dbm.iter().enumerate() {
        let bin_start = sweep.start_freq_mhz + idx as f64 * sweep.bin_width_mhz;
        let bin_end = bin_start + sweep.bin_width_mhz;
        if bin_end > ch_start && bin_start < ch_end {
            sum += pwr;
            peak = peak.max(pwr);
            count += 1;
        }
    }
    if count == 0 {
        return Err(SpectrumRadarError::InvalidFrequencyRange);
    }
    let mean_power_dbm = sum / count as f64;
    let peak_excess = (peak - floor_dbm).max(0.0);
    let mean_excess = (mean_power_dbm - floor_dbm).max(0.0);
    let score = (-0.1 * (0.6 * peak_excess + 0.4 * mean_excess)).exp();
    Ok(ChannelScore {
        channel_id: channel.id,
        center_freq_mhz: channel.center_freq_mhz,
        noise_floor_dbm: floor_dbm,
        peak_power_dbm: peak,
        mean_power_dbm,
        score,
        is_clean: peak_excess < config.interference_margin_db,
    })
}

/// Scores candidate RF channels against a sweep and sorts cleanest first.
pub fn score_channels(
    sweep: &SpectrumSweep,
    channels: &[SpectrumChannel],
    config: &RadarConfig,
) -> Result<Vec<ChannelScore>, SpectrumRadarError> {
    config.validate()?;
    let floor_dbm = estimate_noise_floor_dbm(&sweep.powers_dbm, config.noise_percentile)?;
    let mut scores = Vec::with_capacity(channels.len());
    for ch in channels {
        match score_channel(sweep, ch, floor_dbm, config) {
            Ok(score) => scores.push(score),
            Err(SpectrumRadarError::InvalidFrequencyRange) => continue,
            Err(err) => return Err(err),
        }
    }
    scores.sort_by(|a, b| b.score.total_cmp(&a.score));
    Ok(scores)
}

/// Selects the highest-scoring clean candidate channel if any exists.
pub fn select_cleanest_channel(
    sweep: &SpectrumSweep,
    channels: &[SpectrumChannel],
    config: &RadarConfig,
) -> Result<Option<ChannelScore>, SpectrumRadarError> {
    let scores = score_channels(sweep, channels, config)?;
    Ok(scores.into_iter().find(|s| s.is_clean))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_invalid_sweeps_and_configs() {
        assert_eq!(
            SpectrumSweep::new(0.0, 2400.0, 1.0, vec![]),
            Err(SpectrumRadarError::EmptySweep)
        );
        assert_eq!(
            SpectrumSweep::new(0.0, 0.0, 1.0, vec![-95.0]),
            Err(SpectrumRadarError::InvalidFrequencyRange)
        );
        assert_eq!(
            SpectrumSweep::new(0.0, 2400.0, 1.0, vec![f64::NAN]),
            Err(SpectrumRadarError::NonFinitePower)
        );
        let bad_cfg = RadarConfig {
            noise_percentile: 1.5,
            ..RadarConfig::default()
        };
        assert_eq!(bad_cfg.validate(), Err(SpectrumRadarError::InvalidConfig));
    }

    #[test]
    fn estimates_noise_floor_robustly_with_jammers() {
        let bins = vec![-96.0, -95.0, -94.0, -95.0, -94.0, -96.0, -40.0, -35.0];
        let floor = estimate_noise_floor_dbm(&bins, 0.25).unwrap();
        assert!((floor - (-95.25)).abs() < 1e-6);
        assert_eq!(
            estimate_noise_floor_dbm(&[], 0.25),
            Err(SpectrumRadarError::EmptySweep)
        );
    }

    #[test]
    fn waterfall_bounds_and_averages_sweeps() {
        let mut wf = SpectrumWaterfall::new(2).unwrap();
        let s1 = SpectrumSweep::new(1.0, 2400.0, 1.0, vec![-90.0, -80.0]).unwrap();
        let s2 = SpectrumSweep::new(2.0, 2400.0, 1.0, vec![-94.0, -60.0]).unwrap();
        let s3 = SpectrumSweep::new(3.0, 2400.0, 1.0, vec![-90.0, -50.0]).unwrap();
        wf.push_sweep(s1).unwrap();
        wf.push_sweep(s2).unwrap();
        wf.push_sweep(s3).unwrap();
        assert_eq!(wf.len(), 2);
        let mean = wf.mean_sweep().unwrap();
        assert!((mean.powers_dbm[0] - (-92.0)).abs() < 1e-6);
        assert!((mean.powers_dbm[1] - (-55.0)).abs() < 1e-6);
        let bad = SpectrumSweep::new(4.0, 2400.0, 2.0, vec![-90.0, -90.0]).unwrap();
        assert_eq!(
            wf.push_sweep(bad),
            Err(SpectrumRadarError::IncompatibleSweep)
        );
    }

    #[test]
    fn classifies_narrowband_and_wideband_jammers() {
        let mut bins = vec![-95.0; 20];
        bins[2] = -60.0;
        bins[3] = -58.0;
        for b in &mut bins[10..16] {
            *b = -50.0;
        }
        let sweep = SpectrumSweep::new(1.0, 2400.0, 1.0, bins).unwrap();
        let events = classify_interference(&sweep, &RadarConfig::default()).unwrap();
        assert_eq!(events.len(), 2);
        assert_eq!(events[0].class, InterferenceClass::NarrowbandJammer);
        assert!((events[0].bandwidth_mhz - 2.0).abs() < 1e-6);
        assert_eq!(events[1].class, InterferenceClass::WidebandJammer);
        assert!((events[1].bandwidth_mhz - 6.0).abs() < 1e-6);
    }

    #[test]
    fn scores_and_selects_cleanest_channel() {
        let mut bins = vec![-95.0; 30];
        for b in &mut bins[2..8] {
            *b = -55.0;
        }
        let sweep = SpectrumSweep::new(1.0, 2400.0, 1.0, bins).unwrap();
        let ch1 = SpectrumChannel::new(1, 2405.0, 6.0, -95.0).unwrap();
        let ch2 = SpectrumChannel::new(2, 2420.0, 6.0, -95.0).unwrap();
        let scores = score_channels(&sweep, &[ch1, ch2], &RadarConfig::default()).unwrap();
        assert_eq!(scores[0].channel_id, 2);
        assert!(scores[0].is_clean);
        assert!(!scores[1].is_clean);
        let best = select_cleanest_channel(&sweep, &[ch1, ch2], &RadarConfig::default()).unwrap();
        assert_eq!(best.map(|s| s.channel_id), Some(2));
    }

    #[test]
    fn returns_none_when_all_channels_are_jammed() {
        let mut bins = vec![-95.0; 20];
        for b in &mut bins[0..12] {
            *b = -50.0;
        }
        let sweep = SpectrumSweep::new(1.0, 2400.0, 1.0, bins).unwrap();
        let ch1 = SpectrumChannel::new(1, 2405.0, 6.0, -95.0).unwrap();
        let best = select_cleanest_channel(&sweep, &[ch1], &RadarConfig::default()).unwrap();
        assert!(best.is_none());
    }

    #[test]
    fn scores_narrow_in_sweep_channel_and_skips_out_of_sweep_candidates() {
        let cfg = RadarConfig::default();
        let quiet = SpectrumSweep::new(1.0, 860.0, 1.0, vec![-95.0; 20]).unwrap();
        let narrow = SpectrumChannel::new(1, 868.1, 0.125, -95.0).unwrap();
        let wide = SpectrumChannel::new(2, 870.0, 2.0, -95.0).unwrap();
        let outside = SpectrumChannel::new(3, 915.0, 0.125, -95.0).unwrap();

        let q = score_channel(&quiet, &narrow, -95.0, &cfg).unwrap();
        assert!((q.score - 1.0).abs() < 1e-6);
        assert!(q.is_clean);
        assert_eq!(
            score_channel(&quiet, &outside, -95.0, &cfg),
            Err(SpectrumRadarError::InvalidFrequencyRange)
        );

        let mut jammed_bins = vec![-95.0; 20];
        jammed_bins[8] = -40.0;
        let jammed = SpectrumSweep::new(2.0, 860.0, 1.0, jammed_bins).unwrap();
        assert!(
            !score_channel(&jammed, &narrow, -95.0, &cfg)
                .unwrap()
                .is_clean
        );

        let best = select_cleanest_channel(&jammed, &[outside, narrow, wide], &cfg).unwrap();
        assert_eq!(best.map(|s| s.channel_id), Some(2));
    }

    #[test]
    fn rejects_non_finite_floor_in_score_channel() {
        let cfg = RadarConfig::default();
        let sweep = SpectrumSweep::new(1.0, 2400.0, 1.0, vec![-95.0; 10]).unwrap();
        let ch = SpectrumChannel::new(1, 2405.0, 2.0, -95.0).unwrap();
        assert_eq!(
            score_channel(&sweep, &ch, f64::NAN, &cfg),
            Err(SpectrumRadarError::NonFinitePower)
        );
        assert_eq!(
            score_channel(&sweep, &ch, f64::INFINITY, &cfg),
            Err(SpectrumRadarError::NonFinitePower)
        );
    }
}
