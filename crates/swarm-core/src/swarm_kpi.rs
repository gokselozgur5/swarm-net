//! Real-time mission KPI and SLA aggregator for swarm telemetry.

use std::collections::VecDeque;
use std::fmt;

/// Errors returned by KPI configuration, sample validation, or aggregation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum KpiError {
    InvalidConfig,
    InvalidSample,
    EmptyWindow,
}

impl fmt::Display for KpiError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidConfig => write!(f, "kpi configuration is invalid"),
            Self::InvalidSample => write!(f, "kpi sample is invalid"),
            Self::EmptyWindow => write!(f, "kpi report window is empty"),
        }
    }
}

impl std::error::Error for KpiError {}

/// Overall SLA compliance classification derived from the 0-100 SLA score.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum SlaTier {
    Breached,
    Degraded,
    Compliant,
    Optimal,
}

/// Individual mission metrics tracked against SLA thresholds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SlaMetric {
    PacketLoss,
    EnergyEfficiency,
    FormationError,
    CompletionRate,
    OverallSlaScore,
}

/// Relative weights for combining the four mission KPI components.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct KpiWeights {
    pub packet_loss: f64,
    pub energy_efficiency: f64,
    pub formation_error: f64,
    pub completion_rate: f64,
}

impl Default for KpiWeights {
    fn default() -> Self {
        Self {
            packet_loss: 0.25,
            energy_efficiency: 0.25,
            formation_error: 0.25,
            completion_rate: 0.25,
        }
    }
}

impl KpiWeights {
    /// Validates finite non-negative weights with a positive sum.
    pub fn validate(&self) -> Result<(), KpiError> {
        let vals = [
            self.packet_loss,
            self.energy_efficiency,
            self.formation_error,
            self.completion_rate,
        ];
        if vals.iter().any(|v| !v.is_finite() || *v < 0.0) || vals.iter().sum::<f64>() <= 0.0 {
            return Err(KpiError::InvalidConfig);
        }
        Ok(())
    }
}

/// Aggregator weights, SLA thresholds, and rolling window configuration.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct KpiConfig {
    pub weights: KpiWeights,
    pub formation_error_scale_m: f64,
    pub max_packet_loss: f64,
    pub min_energy_efficiency: f64,
    pub max_formation_error_m: f64,
    pub min_completion_rate: f64,
    pub min_sla_score: f64,
    pub window_size: usize,
}

impl Default for KpiConfig {
    fn default() -> Self {
        Self {
            weights: KpiWeights::default(),
            formation_error_scale_m: 10.0,
            max_packet_loss: 0.05,
            min_energy_efficiency: 0.70,
            max_formation_error_m: 2.5,
            min_completion_rate: 0.85,
            min_sla_score: 75.0,
            window_size: 32,
        }
    }
}

impl KpiConfig {
    /// Validates weights, threshold bounds, and rolling window capacity.
    pub fn validate(&self) -> Result<(), KpiError> {
        self.weights.validate()?;
        let unit_ok = [
            self.max_packet_loss,
            self.min_energy_efficiency,
            self.min_completion_rate,
        ]
        .iter()
        .all(|v| v.is_finite() && (0.0..=1.0).contains(v));
        let scales_ok = self.formation_error_scale_m.is_finite()
            && self.formation_error_scale_m > 0.0
            && self.max_formation_error_m.is_finite()
            && self.max_formation_error_m >= 0.0
            && self.min_sla_score.is_finite()
            && (0.0..=100.0).contains(&self.min_sla_score);
        if !unit_ok || !scales_ok || self.window_size == 0 {
            return Err(KpiError::InvalidConfig);
        }
        Ok(())
    }
}

/// Instantaneous mission telemetry sample for SLA evaluation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct KpiSample {
    pub timestamp_ms: u64,
    pub packet_loss: f64,
    pub energy_efficiency: f64,
    pub formation_error_m: f64,
    pub completion_rate: f64,
}

impl KpiSample {
    /// Validates that all metrics are finite and within physical bounds.
    pub fn validate(&self) -> Result<(), KpiError> {
        let unit_ok = [
            self.packet_loss,
            self.energy_efficiency,
            self.completion_rate,
        ]
        .iter()
        .all(|v| v.is_finite() && (0.0..=1.0).contains(v));
        if !unit_ok || !self.formation_error_m.is_finite() || self.formation_error_m < 0.0 {
            return Err(KpiError::InvalidSample);
        }
        Ok(())
    }
}

/// Aggregated mission SLA assessment with component scores and breaches.
#[derive(Debug, Clone, PartialEq)]
pub struct KpiReport {
    pub sla_score: f64,
    pub tier: SlaTier,
    pub packet_loss_score: f64,
    pub energy_efficiency_score: f64,
    pub formation_error_score: f64,
    pub completion_rate_score: f64,
    pub breaches: Vec<SlaMetric>,
    pub sample_count: usize,
}

/// Converts packet loss ratio in [0, 1] into a 0-100 component score.
/// Nonfinite measurements receive zero credit.
pub fn score_packet_loss(packet_loss: f64) -> f64 {
    if !packet_loss.is_finite() {
        return 0.0;
    }
    (1.0 - packet_loss.clamp(0.0, 1.0)) * 100.0
}

/// Converts energy efficiency ratio in [0, 1] into a 0-100 component score.
/// Nonfinite measurements receive zero credit.
pub fn score_energy_efficiency(efficiency: f64) -> f64 {
    if !efficiency.is_finite() {
        return 0.0;
    }
    efficiency.clamp(0.0, 1.0) * 100.0
}

/// Converts formation error in meters into a 0-100 score against `scale_m`.
/// Nonfinite measurements or invalid scales receive zero credit.
pub fn score_formation_error(error_m: f64, scale_m: f64) -> f64 {
    if !error_m.is_finite() || !scale_m.is_finite() || scale_m <= 0.0 {
        return 0.0;
    }
    (1.0 - (error_m.max(0.0) / scale_m)).clamp(0.0, 1.0) * 100.0
}

/// Converts completion rate in [0, 1] into a 0-100 component score.
/// Nonfinite measurements receive zero credit.
pub fn score_completion_rate(completion_rate: f64) -> f64 {
    if !completion_rate.is_finite() {
        return 0.0;
    }
    completion_rate.clamp(0.0, 1.0) * 100.0
}

/// Maps a 0-100 SLA score to its corresponding compliance tier.
/// A nonfinite overall score is classified as breached.
pub fn classify_sla_tier(sla_score: f64) -> SlaTier {
    if !sla_score.is_finite() {
        return SlaTier::Breached;
    }
    if sla_score >= 90.0 {
        SlaTier::Optimal
    } else if sla_score >= 75.0 {
        SlaTier::Compliant
    } else if sla_score >= 50.0 {
        SlaTier::Degraded
    } else {
        SlaTier::Breached
    }
}

/// Computes the weighted 0-100 SLA score from the four component scores.
pub fn compute_sla_score(components: [f64; 4], weights: &KpiWeights) -> Result<f64, KpiError> {
    weights.validate()?;
    let w = [
        weights.packet_loss,
        weights.energy_efficiency,
        weights.formation_error,
        weights.completion_rate,
    ];
    let max_w = w.iter().copied().fold(0.0, f64::max);
    let scaled = [w[0] / max_w, w[1] / max_w, w[2] / max_w, w[3] / max_w];
    let total_w: f64 = scaled.iter().sum();
    let weighted = components
        .iter()
        .zip(scaled.iter())
        .map(|(s, wt)| s * wt)
        .sum::<f64>();
    let score = weighted / total_w;
    if !score.is_finite() {
        return Err(KpiError::InvalidConfig);
    }
    Ok(score.clamp(0.0, 100.0))
}

/// Identifies which individual metrics or overall SLA score violate `cfg`.
/// Each unavailable measurement is reported as a breach of its own metric.
pub fn detect_sla_breaches(sample: &KpiSample, sla_score: f64, cfg: &KpiConfig) -> Vec<SlaMetric> {
    let mut breaches = Vec::new();
    if !sample.packet_loss.is_finite() || sample.packet_loss > cfg.max_packet_loss {
        breaches.push(SlaMetric::PacketLoss);
    }
    if !sample.energy_efficiency.is_finite() || sample.energy_efficiency < cfg.min_energy_efficiency
    {
        breaches.push(SlaMetric::EnergyEfficiency);
    }
    if !sample.formation_error_m.is_finite() || sample.formation_error_m > cfg.max_formation_error_m
    {
        breaches.push(SlaMetric::FormationError);
    }
    if !sample.completion_rate.is_finite() || sample.completion_rate < cfg.min_completion_rate {
        breaches.push(SlaMetric::CompletionRate);
    }
    if !sla_score.is_finite() || sla_score < cfg.min_sla_score {
        breaches.push(SlaMetric::OverallSlaScore);
    }
    breaches
}

/// Evaluates a single telemetry sample into a full KPI and SLA report.
pub fn evaluate_kpi_sample(sample: &KpiSample, cfg: &KpiConfig) -> Result<KpiReport, KpiError> {
    cfg.validate()?;
    sample.validate()?;
    let packet_loss_score = score_packet_loss(sample.packet_loss);
    let energy_efficiency_score = score_energy_efficiency(sample.energy_efficiency);
    let formation_error_score =
        score_formation_error(sample.formation_error_m, cfg.formation_error_scale_m);
    let completion_rate_score = score_completion_rate(sample.completion_rate);
    let components = [
        packet_loss_score,
        energy_efficiency_score,
        formation_error_score,
        completion_rate_score,
    ];
    let sla_score = compute_sla_score(components, &cfg.weights)?;
    let tier = classify_sla_tier(sla_score);
    let breaches = detect_sla_breaches(sample, sla_score, cfg);
    Ok(KpiReport {
        sla_score,
        tier,
        packet_loss_score,
        energy_efficiency_score,
        formation_error_score,
        completion_rate_score,
        breaches,
        sample_count: 1,
    })
}

/// Rolling-window mission KPI aggregator and SLA monitor.
#[derive(Debug, Clone)]
pub struct SwarmKpiAggregator {
    config: KpiConfig,
    window: VecDeque<KpiSample>,
}

impl SwarmKpiAggregator {
    /// Creates a new rolling KPI aggregator after validating `config`.
    pub fn new(config: KpiConfig) -> Result<Self, KpiError> {
        config.validate()?;
        Ok(Self {
            config,
            window: VecDeque::with_capacity(config.window_size),
        })
    }

    /// Returns the number of samples currently buffered in the window.
    pub fn sample_count(&self) -> usize {
        self.window.len()
    }

    /// Clears all buffered telemetry samples from the rolling window.
    pub fn clear(&mut self) {
        self.window.clear();
    }

    /// Pushes a validated sample into the rolling window and returns the updated report.
    pub fn push(&mut self, sample: KpiSample) -> Result<KpiReport, KpiError> {
        sample.validate()?;
        let mut next = self.window.clone();
        if next.len() == self.config.window_size {
            next.pop_front();
        }
        next.push_back(sample);
        let previous = std::mem::replace(&mut self.window, next);
        self.report().inspect_err(|_| self.window = previous)
    }

    /// Computes the rolling-window mean KPI and SLA report.
    pub fn report(&self) -> Result<KpiReport, KpiError> {
        let count = self.window.len();
        if count == 0 {
            return Err(KpiError::EmptyWindow);
        }
        let mean_sample = KpiSample {
            timestamp_ms: self.window.back().map_or(0, |s| s.timestamp_ms),
            packet_loss: finite_mean(self.window.iter().map(|s| s.packet_loss))?,
            energy_efficiency: finite_mean(self.window.iter().map(|s| s.energy_efficiency))?,
            formation_error_m: finite_mean(self.window.iter().map(|s| s.formation_error_m))?,
            completion_rate: finite_mean(self.window.iter().map(|s| s.completion_rate))?,
        };
        let mut report = evaluate_kpi_sample(&mean_sample, &self.config)?;
        report.sample_count = count;
        Ok(report)
    }
}

fn finite_mean(values: impl Iterator<Item = f64> + Clone) -> Result<f64, KpiError> {
    let n = values.clone().count();
    if n == 0 {
        return Err(KpiError::EmptyWindow);
    }
    let width = n as f64;
    let sum: f64 = values.clone().sum();
    let mean = if sum.is_finite() {
        sum / width
    } else {
        let peak = values.clone().fold(0.0_f64, f64::max);
        let scaled_sum: f64 = values.map(|value| value / peak).sum();
        (scaled_sum / width) * peak
    };
    if mean.is_finite() {
        Ok(mean)
    } else {
        Err(KpiError::InvalidSample)
    }
}

/// Returns the final rolling-window KPI report for ordered archived samples.
pub fn summarize_kpi_archive(
    samples: &[KpiSample],
    config: &KpiConfig,
) -> Result<KpiReport, KpiError> {
    config.validate()?;
    if samples.is_empty() {
        return Err(KpiError::EmptyWindow);
    }
    for sample in samples {
        sample.validate()?;
    }
    let keep = samples.len().min(config.window_size);
    compute_rolling_report(&samples[samples.len() - keep..], config)
}

fn compute_rolling_report(window: &[KpiSample], config: &KpiConfig) -> Result<KpiReport, KpiError> {
    let count = window.len();
    if count == 0 {
        return Err(KpiError::EmptyWindow);
    }
    let mean_sample = KpiSample {
        timestamp_ms: window.last().map_or(0, |s| s.timestamp_ms),
        packet_loss: finite_mean(window.iter().map(|s| s.packet_loss))?,
        energy_efficiency: finite_mean(window.iter().map(|s| s.energy_efficiency))?,
        formation_error_m: finite_mean(window.iter().map(|s| s.formation_error_m))?,
        completion_rate: finite_mean(window.iter().map(|s| s.completion_rate))?,
    };
    let mut report = evaluate_kpi_sample(&mean_sample, config)?;
    report.sample_count = count;
    Ok(report)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn construct_kpi() -> Result<(), Box<dyn std::error::Error>> {
        let _aggregator = SwarmKpiAggregator::new(KpiConfig::default())?;
        Ok(())
    }

    #[test]
    fn unavailable_measurements_cannot_pass_standalone_reports() {
        for missing in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert_eq!(score_packet_loss(missing), 0.0);
            assert_eq!(score_energy_efficiency(missing), 0.0);
            assert_eq!(score_formation_error(missing, 10.0), 0.0);
            assert_eq!(score_completion_rate(missing), 0.0);
            assert_eq!(classify_sla_tier(missing), SlaTier::Breached);
            let sample = KpiSample {
                packet_loss: missing,
                energy_efficiency: missing,
                formation_error_m: missing,
                completion_rate: missing,
                ..nominal_sample()
            };
            assert_eq!(
                detect_sla_breaches(&sample, missing, &KpiConfig::default()),
                vec![
                    SlaMetric::PacketLoss,
                    SlaMetric::EnergyEfficiency,
                    SlaMetric::FormationError,
                    SlaMetric::CompletionRate,
                    SlaMetric::OverallSlaScore,
                ]
            );
        }
    }

    #[test]
    fn constructor_question_mark_and_empty_window_display() {
        construct_kpi().unwrap();
        let err = SwarmKpiAggregator::new(KpiConfig::default())
            .unwrap()
            .report()
            .unwrap_err();
        assert_eq!(err, KpiError::EmptyWindow);
        assert_eq!(err.to_string(), "kpi report window is empty");
    }

    fn nominal_sample() -> KpiSample {
        KpiSample {
            timestamp_ms: 1_000,
            packet_loss: 0.02,
            energy_efficiency: 0.90,
            formation_error_m: 0.5,
            completion_rate: 0.96,
        }
    }

    #[test]
    fn test_config_and_weights_validation() {
        assert!(KpiConfig::default().validate().is_ok());

        let zero_weights = KpiWeights {
            packet_loss: 0.0,
            energy_efficiency: 0.0,
            formation_error: 0.0,
            completion_rate: 0.0,
        };
        assert_eq!(zero_weights.validate(), Err(KpiError::InvalidConfig));

        let mut bad_cfg = KpiConfig::default();
        bad_cfg.window_size = 0;
        assert_eq!(bad_cfg.validate(), Err(KpiError::InvalidConfig));

        bad_cfg = KpiConfig::default();
        bad_cfg.formation_error_scale_m = 0.0;
        assert_eq!(bad_cfg.validate(), Err(KpiError::InvalidConfig));
    }

    #[test]
    fn test_sample_validation_rejects_out_of_bounds_and_nan() {
        assert!(nominal_sample().validate().is_ok());

        let mut bad = nominal_sample();
        bad.packet_loss = 1.1;
        assert_eq!(bad.validate(), Err(KpiError::InvalidSample));

        bad = nominal_sample();
        bad.formation_error_m = -0.1;
        assert_eq!(bad.validate(), Err(KpiError::InvalidSample));

        bad = nominal_sample();
        bad.energy_efficiency = f64::NAN;
        assert_eq!(bad.validate(), Err(KpiError::InvalidSample));
    }

    #[test]
    fn test_component_scoring_and_tier_classification() {
        assert!((score_packet_loss(0.0) - 100.0).abs() < 1e-9);
        assert!((score_packet_loss(0.25) - 75.0).abs() < 1e-9);
        assert!((score_energy_efficiency(0.82) - 82.0).abs() < 1e-9);
        assert!((score_formation_error(2.5, 10.0) - 75.0).abs() < 1e-9);
        assert!((score_formation_error(15.0, 10.0) - 0.0).abs() < 1e-9);
        assert!((score_completion_rate(0.95) - 95.0).abs() < 1e-9);

        assert_eq!(classify_sla_tier(95.0), SlaTier::Optimal);
        assert_eq!(classify_sla_tier(90.0), SlaTier::Optimal);
        assert_eq!(classify_sla_tier(80.0), SlaTier::Compliant);
        assert_eq!(classify_sla_tier(60.0), SlaTier::Degraded);
        assert_eq!(classify_sla_tier(49.9), SlaTier::Breached);
    }

    #[test]
    fn test_equal_weights_agree_across_scales() {
        let perfect = [100.0; 4];
        let unit = KpiWeights {
            packet_loss: 1.0,
            energy_efficiency: 1.0,
            formation_error: 1.0,
            completion_rate: 1.0,
        };
        let huge = KpiWeights {
            packet_loss: 1e308,
            energy_efficiency: 1e308,
            formation_error: 1e308,
            completion_rate: 1e308,
        };
        let a = compute_sla_score(perfect, &unit).unwrap();
        let b = compute_sla_score(perfect, &huge).unwrap();
        assert!(a.is_finite() && b.is_finite());
        assert!((a - b).abs() < 1e-9 && (b - 100.0).abs() < 1e-9);
    }

    #[test]
    fn test_evaluate_sample_and_breach_detection() {
        let cfg = KpiConfig::default();
        let ok_report = evaluate_kpi_sample(&nominal_sample(), &cfg).unwrap();
        assert_eq!(ok_report.tier, SlaTier::Optimal);
        assert!(ok_report.breaches.is_empty());
        assert!(ok_report.sla_score > 90.0);

        let degraded = KpiSample {
            timestamp_ms: 2_000,
            packet_loss: 0.60,
            energy_efficiency: 0.30,
            formation_error_m: 8.0,
            completion_rate: 0.40,
        };
        let bad_report = evaluate_kpi_sample(&degraded, &cfg).unwrap();
        assert_eq!(bad_report.tier, SlaTier::Breached);
        assert_eq!(bad_report.breaches.len(), 5);
    }

    #[test]
    fn test_rolling_aggregator_eviction_and_clear() {
        let mut cfg = KpiConfig::default();
        cfg.window_size = 2;
        let mut agg = SwarmKpiAggregator::new(cfg).unwrap();
        assert_eq!(agg.report().unwrap_err(), KpiError::EmptyWindow);

        let low = KpiSample {
            timestamp_ms: 1,
            packet_loss: 0.40,
            energy_efficiency: 0.40,
            formation_error_m: 8.0,
            completion_rate: 0.40,
        };
        agg.push(low).unwrap();
        agg.push(nominal_sample()).unwrap();
        let mid = agg.push(nominal_sample()).unwrap();
        assert_eq!(agg.sample_count(), 2);
        assert_eq!(mid.sample_count, 2);
        assert_eq!(mid.tier, SlaTier::Optimal);

        agg.clear();
        assert_eq!(agg.sample_count(), 0);
        assert_eq!(agg.report().unwrap_err(), KpiError::EmptyWindow);
    }

    #[test]
    fn test_custom_weights_normalization() {
        let weights = KpiWeights {
            packet_loss: 3.0,
            energy_efficiency: 1.0,
            formation_error: 0.0,
            completion_rate: 0.0,
        };
        let score = compute_sla_score([80.0, 100.0, 0.0, 0.0], &weights).unwrap();
        assert!((score - 85.0).abs() < 1e-9);
    }

    fn push_final_report(cfg: &KpiConfig, samples: &[KpiSample]) -> KpiReport {
        let mut agg = SwarmKpiAggregator::new(*cfg).unwrap();
        let mut last = agg.push(samples[0]).unwrap();
        for sample in &samples[1..] {
            last = agg.push(*sample).unwrap();
        }
        last
    }

    #[test]
    fn test_offline_archive_matches_push_final_report() {
        let mut cfg = KpiConfig::default();
        cfg.window_size = 3;
        let dropped = KpiSample {
            timestamp_ms: 1,
            packet_loss: 0.40,
            energy_efficiency: 0.40,
            formation_error_m: 8.0,
            completion_rate: 0.40,
        };
        let first = KpiSample {
            timestamp_ms: 2,
            packet_loss: 0.10,
            energy_efficiency: 0.80,
            formation_error_m: 1.0,
            completion_rate: 0.90,
        };
        let last = KpiSample {
            timestamp_ms: 4,
            packet_loss: 0.01,
            energy_efficiency: 0.99,
            formation_error_m: 0.1,
            completion_rate: 0.99,
        };
        let archive = [dropped, first, nominal_sample(), last];
        let offline = summarize_kpi_archive(&archive, &cfg).unwrap();
        assert_eq!(offline.sample_count, 3);
        assert_eq!(offline, push_final_report(&cfg, &archive));
    }

    #[test]
    fn test_offline_archive_validates_rows_outside_final_window() {
        let mut cfg = KpiConfig::default();
        cfg.window_size = 2;
        let bad = KpiSample {
            timestamp_ms: 1,
            packet_loss: 2.0,
            energy_efficiency: 0.5,
            formation_error_m: 0.1,
            completion_rate: 0.5,
        };
        let ok = nominal_sample();
        assert_eq!(
            summarize_kpi_archive(&[bad, ok, ok], &cfg),
            Err(KpiError::InvalidSample)
        );
    }

    fn extreme_sample(timestamp_ms: u64) -> KpiSample {
        KpiSample {
            timestamp_ms,
            packet_loss: 0.0,
            energy_efficiency: 1.0,
            formation_error_m: f64::MAX,
            completion_rate: 1.0,
        }
    }

    #[test]
    fn test_failed_rolling_update_preserves_window() {
        let mut cfg = KpiConfig::default();
        cfg.window_size = 2;
        let mut partial = SwarmKpiAggregator::new(cfg).unwrap();
        let first = partial.push(extreme_sample(1)).unwrap();
        let second = partial.push(extreme_sample(2)).unwrap();
        assert!(second.sla_score.is_finite());
        assert_eq!(second.sample_count, 2);
        assert_eq!(second.formation_error_score, first.formation_error_score);

        let mut full = SwarmKpiAggregator::new(cfg).unwrap();
        let mut control = SwarmKpiAggregator::new(cfg).unwrap();
        for sample in [nominal_sample(), extreme_sample(3)] {
            full.push(sample).unwrap();
            control.push(sample).unwrap();
        }
        let kept = full.report().unwrap();
        let kept_count = full.sample_count();
        let mut rejected = nominal_sample();
        rejected.packet_loss = f64::INFINITY;
        assert_eq!(full.push(rejected), Err(KpiError::InvalidSample));
        assert_eq!(full.sample_count(), kept_count);
        assert_eq!(full.report().unwrap(), kept);
        let third = full.push(extreme_sample(4)).unwrap();
        assert!(third.sla_score.is_finite());
        assert_eq!(third.sample_count, 2);
        let follow = nominal_sample();
        control.push(extreme_sample(4)).unwrap();
        assert_eq!(full.push(follow).unwrap(), control.push(follow).unwrap());
    }

    #[test]
    fn test_offline_archive_identical_extreme_finite_rows() {
        let cfg = KpiConfig::default();
        let row = extreme_sample(7);
        let one = summarize_kpi_archive(std::slice::from_ref(&row), &cfg).unwrap();
        assert_eq!(one.sample_count, 1);
        assert!(one.sla_score.is_finite());
        let pair = [row, extreme_sample(8)];
        let two = summarize_kpi_archive(&pair, &cfg).unwrap();
        assert_eq!(two.sample_count, 2);
        assert_eq!(two.sla_score, one.sla_score);
        assert_eq!(two.tier, one.tier);
        assert_eq!(two.packet_loss_score, one.packet_loss_score);
        assert_eq!(two.energy_efficiency_score, one.energy_efficiency_score);
        assert_eq!(two.formation_error_score, one.formation_error_score);
        assert_eq!(two.completion_rate_score, one.completion_rate_score);
        assert_eq!(two.breaches, one.breaches);
        let mut agg = SwarmKpiAggregator::new(cfg).unwrap();
        agg.push(pair[0]).unwrap();
        agg.push(pair[1]).unwrap();
        let rolled = agg.report().unwrap();
        assert_eq!(rolled.sample_count, 2);
        assert_eq!(rolled.formation_error_score, one.formation_error_score);
        assert_eq!(rolled.breaches, one.breaches);
    }

    #[test]
    fn test_offline_archive_extreme_mean_at_odd_widths() {
        for width in [1, 2, 3, 4, 9] {
            let config = KpiConfig {
                window_size: width,
                ..KpiConfig::default()
            };
            let rows: Vec<_> = (0..width).map(|i| extreme_sample(i as u64)).collect();
            let mut expected = summarize_kpi_archive(&rows[..1], &config).unwrap();
            expected.sample_count = width;
            assert_eq!(summarize_kpi_archive(&rows, &config).unwrap(), expected);
            let mut rolling = SwarmKpiAggregator::new(config).unwrap();
            for row in rows {
                rolling.push(row).unwrap();
            }
            assert_eq!(rolling.report().unwrap(), expected);
        }
        let mixed = [f64::MAX, f64::MAX, 0.0, 0.0];
        assert_eq!(finite_mean(mixed.into_iter()), Ok(f64::MAX / 2.0));
    }

    #[test]
    fn test_offline_archive_empty_and_invalid_config() {
        let cfg = KpiConfig::default();
        assert_eq!(summarize_kpi_archive(&[], &cfg), Err(KpiError::EmptyWindow));
        let mut bad_cfg = cfg;
        bad_cfg.window_size = 0;
        assert_eq!(
            summarize_kpi_archive(&[nominal_sample()], &bad_cfg),
            Err(KpiError::InvalidConfig)
        );
    }

    #[test]
    fn test_offline_archive_large_finite_rows_at_common_widths() {
        for window_size in [32_usize, 512, 8192] {
            let mut cfg = KpiConfig::default();
            cfg.window_size = window_size;
            let row_count = window_size * 4;
            let archive: Vec<_> = (0..row_count)
                .map(|i| KpiSample {
                    timestamp_ms: i as u64,
                    packet_loss: 0.01,
                    energy_efficiency: 0.92,
                    formation_error_m: 0.2,
                    completion_rate: 0.95,
                })
                .collect();
            let tail = &archive[archive.len() - window_size..];
            let n = window_size as f64;
            let mean = KpiSample {
                timestamp_ms: tail[window_size - 1].timestamp_ms,
                packet_loss: tail.iter().map(|s| s.packet_loss).sum::<f64>() / n,
                energy_efficiency: tail.iter().map(|s| s.energy_efficiency).sum::<f64>() / n,
                formation_error_m: tail.iter().map(|s| s.formation_error_m).sum::<f64>() / n,
                completion_rate: tail.iter().map(|s| s.completion_rate).sum::<f64>() / n,
            };
            let mut expected = evaluate_kpi_sample(&mean, &cfg).unwrap();
            expected.sample_count = window_size;
            let offline = summarize_kpi_archive(&archive, &cfg).unwrap();
            assert_eq!(offline.sample_count, window_size);
            assert_eq!(offline.sla_score, expected.sla_score);
            assert_eq!(offline.packet_loss_score, expected.packet_loss_score);
            assert_eq!(
                offline.energy_efficiency_score,
                expected.energy_efficiency_score
            );
            assert_eq!(
                offline.formation_error_score,
                expected.formation_error_score
            );
            assert_eq!(
                offline.completion_rate_score,
                expected.completion_rate_score
            );
        }
    }
}
