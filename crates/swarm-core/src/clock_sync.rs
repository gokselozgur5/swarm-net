//! Swarm NTP/PTP-style clock offset, RTT, outlier rejection, and drift estimation.

/// Errors returned by clock synchronization calculations and filter operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ClockSyncError {
    NonFiniteInput,
    InvalidTimestampOrder,
    NegativeRtt,
    ExcessiveRtt,
    OutlierRejected,
    InsufficientSamples,
    InvalidConfig(&'static str),
}

/// Four-timestamp NTP/PTP handshake exchange in seconds.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TimestampExchange {
    pub t1_tx_s: f64,
    pub t2_rx_s: f64,
    pub t3_tx_s: f64,
    pub t4_rx_s: f64,
}

/// Derived delay and clock offset from a single handshake exchange.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ClockSample {
    pub local_midpoint_s: f64,
    pub remote_midpoint_s: f64,
    pub rtt_s: f64,
    pub one_way_delay_s: f64,
    pub offset_s: f64,
}

fn ensure_finite(values: &[f64]) -> Result<(), ClockSyncError> {
    if values.iter().any(|v| !v.is_finite()) {
        return Err(ClockSyncError::NonFiniteInput);
    }
    Ok(())
}

impl TimestampExchange {
    /// Creates and validates a four-timestamp exchange.
    pub fn new(
        t1_tx_s: f64,
        t2_rx_s: f64,
        t3_tx_s: f64,
        t4_rx_s: f64,
    ) -> Result<Self, ClockSyncError> {
        let exchange = Self {
            t1_tx_s,
            t2_rx_s,
            t3_tx_s,
            t4_rx_s,
        };
        exchange.validate()?;
        Ok(exchange)
    }

    /// Validates that timestamps are finite and monotonically ordered per clock.
    pub fn validate(&self) -> Result<(), ClockSyncError> {
        ensure_finite(&[self.t1_tx_s, self.t2_rx_s, self.t3_tx_s, self.t4_rx_s])?;
        if self.t4_rx_s < self.t1_tx_s || self.t3_tx_s < self.t2_rx_s {
            return Err(ClockSyncError::InvalidTimestampOrder);
        }
        Ok(())
    }
}

/// Computes round-trip delay and clock offset from a four-timestamp handshake.
///
/// Offset uses the convention `remote_time = local_time + offset_s`.
pub fn compute_exchange_sample(exchange: TimestampExchange) -> Result<ClockSample, ClockSyncError> {
    exchange.validate()?;
    let rtt_s = (exchange.t4_rx_s - exchange.t1_tx_s) - (exchange.t3_tx_s - exchange.t2_rx_s);
    let offset_s =
        0.5 * ((exchange.t2_rx_s - exchange.t1_tx_s) + (exchange.t3_tx_s - exchange.t4_rx_s));
    let local_midpoint_s = 0.5 * (exchange.t1_tx_s + exchange.t4_rx_s);
    let remote_midpoint_s = 0.5 * (exchange.t2_rx_s + exchange.t3_tx_s);
    ensure_finite(&[rtt_s, offset_s, local_midpoint_s, remote_midpoint_s])?;
    if rtt_s < 0.0 {
        return Err(ClockSyncError::NegativeRtt);
    }
    Ok(ClockSample {
        local_midpoint_s,
        remote_midpoint_s,
        rtt_s,
        one_way_delay_s: 0.5 * rtt_s,
        offset_s,
    })
}

/// Configuration parameters for clock outlier filtering and drift estimation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ClockSyncConfig {
    pub max_rtt_s: f64,
    pub mad_sigma: f64,
    pub min_mad_floor_s: f64,
    pub max_skew_ppm: f64,
    pub window_capacity: usize,
    pub min_samples_for_drift: usize,
}

impl Default for ClockSyncConfig {
    fn default() -> Self {
        Self {
            max_rtt_s: 0.250,
            mad_sigma: 3.0,
            min_mad_floor_s: 1e-4,
            max_skew_ppm: 500.0,
            window_capacity: 32,
            min_samples_for_drift: 3,
        }
    }
}

impl ClockSyncConfig {
    /// Validates configuration bounds and window parameters.
    pub fn validate(&self) -> Result<(), ClockSyncError> {
        ensure_finite(&[
            self.max_rtt_s,
            self.mad_sigma,
            self.min_mad_floor_s,
            self.max_skew_ppm,
        ])?;
        if self.max_rtt_s <= 0.0
            || self.mad_sigma <= 0.0
            || self.min_mad_floor_s < 0.0
            || self.max_skew_ppm <= 0.0
        {
            return Err(ClockSyncError::InvalidConfig("thresholds must be positive"));
        }
        if self.window_capacity == 0
            || self.min_samples_for_drift < 2
            || self.min_samples_for_drift > self.window_capacity
        {
            return Err(ClockSyncError::InvalidConfig(
                "invalid window or min drift sample count",
            ));
        }
        Ok(())
    }
}

fn median_of(values: &[f64]) -> f64 {
    let mut sorted = values.to_vec();
    sorted.sort_by(|a, b| a.total_cmp(b));
    let mid = sorted.len() / 2;
    if sorted.len() % 2 == 0 {
        0.5 * (sorted[mid - 1] + sorted[mid])
    } else {
        sorted[mid]
    }
}

/// Filters out samples exceeding `max_rtt_s` or deviating beyond `mad_sigma` scaled MAD.
pub fn reject_outliers(
    samples: &[ClockSample],
    config: ClockSyncConfig,
) -> Result<Vec<ClockSample>, ClockSyncError> {
    config.validate()?;
    let mut valid_rtt = Vec::new();
    for s in samples {
        ensure_finite(&[
            s.local_midpoint_s,
            s.remote_midpoint_s,
            s.rtt_s,
            s.one_way_delay_s,
            s.offset_s,
        ])?;
        if s.rtt_s >= 0.0 && s.rtt_s <= config.max_rtt_s {
            valid_rtt.push(*s);
        }
    }
    if valid_rtt.len() <= 2 {
        return Ok(valid_rtt);
    }
    let offsets: Vec<f64> = valid_rtt.iter().map(|s| s.offset_s).collect();
    let med = median_of(&offsets);
    let deviations: Vec<f64> = offsets.iter().map(|o| (o - med).abs()).collect();
    let scale = ((1.0 / 0.6744897501960817) * median_of(&deviations)).max(config.min_mad_floor_s);
    let limit = config.mad_sigma * scale;
    Ok(valid_rtt
        .into_iter()
        .filter(|s| (s.offset_s - med).abs() <= limit)
        .collect())
}

/// Linear clock offset and skew model referenced to `t_ref_s`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ClockModel {
    pub t_ref_s: f64,
    pub offset_at_ref_s: f64,
    pub skew_s_per_s: f64,
    pub rms_residual_s: f64,
    pub sample_count: usize,
}

impl ClockModel {
    /// Predicts clock offset `remote - local` at `local_time_s`.
    pub fn predict_offset(&self, local_time_s: f64) -> Result<f64, ClockSyncError> {
        ensure_finite(&[
            local_time_s,
            self.t_ref_s,
            self.offset_at_ref_s,
            self.skew_s_per_s,
        ])?;
        Ok(self.offset_at_ref_s + self.skew_s_per_s * (local_time_s - self.t_ref_s))
    }

    /// Converts a local node timestamp into aligned swarm epoch time.
    pub fn local_to_swarm(&self, local_time_s: f64) -> Result<f64, ClockSyncError> {
        Ok(local_time_s + self.predict_offset(local_time_s)?)
    }

    /// Converts an aligned swarm epoch timestamp back into local node time.
    pub fn swarm_to_local(&self, swarm_time_s: f64) -> Result<f64, ClockSyncError> {
        ensure_finite(&[
            swarm_time_s,
            self.t_ref_s,
            self.offset_at_ref_s,
            self.skew_s_per_s,
        ])?;
        let rate = 1.0 + self.skew_s_per_s;
        if rate <= 0.0 {
            return Err(ClockSyncError::InvalidConfig("clock rate must be positive"));
        }
        Ok(self.t_ref_s + (swarm_time_s - self.t_ref_s - self.offset_at_ref_s) / rate)
    }

    /// Returns estimated clock skew in parts per million.
    pub fn skew_ppm(&self) -> f64 {
        self.skew_s_per_s * 1_000_000.0
    }
}

/// Estimates linear clock offset and skew from filtered samples using least squares.
pub fn estimate_linear_drift(
    samples: &[ClockSample],
    config: ClockSyncConfig,
) -> Result<ClockModel, ClockSyncError> {
    config.validate()?;
    if samples.is_empty() {
        return Err(ClockSyncError::InsufficientSamples);
    }
    for s in samples {
        ensure_finite(&[s.local_midpoint_s, s.offset_s])?;
    }
    let n = samples.len() as f64;
    let mean_t = samples.iter().map(|s| s.local_midpoint_s).sum::<f64>() / n;
    let mean_y = samples.iter().map(|s| s.offset_s).sum::<f64>() / n;
    let mut s_tt = 0.0;
    let mut s_ty = 0.0;
    for s in samples {
        let dt = s.local_midpoint_s - mean_t;
        s_tt += dt * dt;
        s_ty += dt * (s.offset_s - mean_y);
    }
    let max_skew = config.max_skew_ppm * 1e-6;
    let skew = if samples.len() >= config.min_samples_for_drift && s_tt > 1e-12 {
        (s_ty / s_tt).clamp(-max_skew, max_skew)
    } else {
        0.0
    };
    let t_ref_s = samples[samples.len() - 1].local_midpoint_s;
    let offset_at_ref_s = mean_y + skew * (t_ref_s - mean_t);
    let sq_err: f64 = samples
        .iter()
        .map(|s| {
            let err = s.offset_s - (offset_at_ref_s + skew * (s.local_midpoint_s - t_ref_s));
            err * err
        })
        .sum();
    Ok(ClockModel {
        t_ref_s,
        offset_at_ref_s,
        skew_s_per_s: skew,
        rms_residual_s: (sq_err / n).sqrt(),
        sample_count: samples.len(),
    })
}

/// Stateful sliding-window clock offset and drift estimator.
#[derive(Debug, Clone)]
pub struct ClockSyncFilter {
    config: ClockSyncConfig,
    samples: Vec<ClockSample>,
    model: Option<ClockModel>,
}

impl ClockSyncFilter {
    /// Creates a new filter after validating `config`.
    pub fn new(config: ClockSyncConfig) -> Result<Self, ClockSyncError> {
        config.validate()?;
        Ok(Self {
            config,
            samples: Vec::new(),
            model: None,
        })
    }

    /// Ingests a four-timestamp exchange, rejecting excessive RTT or outlier spikes.
    pub fn ingest(&mut self, exchange: TimestampExchange) -> Result<ClockModel, ClockSyncError> {
        let sample = compute_exchange_sample(exchange)?;
        if sample.rtt_s > self.config.max_rtt_s {
            return Err(ClockSyncError::ExcessiveRtt);
        }
        self.samples.push(sample);
        if self.samples.len() > self.config.window_capacity {
            self.samples.remove(0);
        }
        let inliers = reject_outliers(&self.samples, self.config)?;
        if !inliers.last().is_some_and(|last| *last == sample) {
            return Err(ClockSyncError::OutlierRejected);
        }
        let model = estimate_linear_drift(&inliers, self.config)?;
        self.model = Some(model);
        Ok(model)
    }

    /// Returns the active clock model if at least one valid sample was ingested.
    pub fn model(&self) -> Option<ClockModel> {
        self.model
    }

    /// Returns the number of retained samples in the filter window.
    pub fn sample_count(&self) -> usize {
        self.samples.len()
    }

    /// Clears all retained samples and resets the active model.
    pub fn reset(&mut self) {
        self.samples.clear();
        self.model = None;
    }

    /// Predicts clock offset at `local_time_s` using the active model.
    pub fn predict_offset(&self, local_time_s: f64) -> Result<f64, ClockSyncError> {
        self.model
            .ok_or(ClockSyncError::InsufficientSamples)?
            .predict_offset(local_time_s)
    }

    /// Converts a local node timestamp to aligned swarm epoch time.
    pub fn local_to_swarm(&self, local_time_s: f64) -> Result<f64, ClockSyncError> {
        self.model
            .ok_or(ClockSyncError::InsufficientSamples)?
            .local_to_swarm(local_time_s)
    }

    /// Converts an aligned swarm epoch timestamp back to local node time.
    pub fn swarm_to_local(&self, swarm_time_s: f64) -> Result<f64, ClockSyncError> {
        self.model
            .ok_or(ClockSyncError::InsufficientSamples)?
            .swarm_to_local(swarm_time_s)
    }
}

/// Converts local node time into swarm epoch time using a calibrated `ClockModel`.
pub fn local_to_swarm_time(local_time_s: f64, model: &ClockModel) -> Result<f64, ClockSyncError> {
    model.local_to_swarm(local_time_s)
}

/// Converts swarm epoch time into local node time using a calibrated `ClockModel`.
pub fn swarm_to_local_time(swarm_time_s: f64, model: &ClockModel) -> Result<f64, ClockSyncError> {
    model.swarm_to_local(swarm_time_s)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn overflowing_sample_leaves_filter_unchanged() {
        let config = ClockSyncConfig::default();
        let mut filter = ClockSyncFilter::new(config).unwrap();
        filter.ingest(make_exchange(10.0, 2.5, 0.01)).unwrap();
        let model = filter.model();
        for remote in [f64::MAX, -f64::MAX] {
            let bad = TimestampExchange::new(20.0, remote, remote, 20.01).unwrap();
            assert_eq!(filter.ingest(bad), Err(ClockSyncError::NonFiniteInput));
            assert_eq!(filter.sample_count(), 1);
            assert_eq!(filter.model(), model);
            assert_eq!(
                compute_exchange_sample(bad),
                Err(ClockSyncError::NonFiniteInput)
            );
        }
        for i in 0..=config.window_capacity {
            filter
                .ingest(make_exchange(30.0 + i as f64, 2.5, 0.01))
                .unwrap();
        }
        assert_eq!(filter.sample_count(), config.window_capacity);
    }

    #[test]
    fn test_exchange_offset_and_rtt() {
        let ex = TimestampExchange::new(10.0, 12.515, 12.525, 10.040).unwrap();
        let sample = compute_exchange_sample(ex).unwrap();
        assert!((sample.rtt_s - 0.030).abs() < 1e-12);
        assert!((sample.one_way_delay_s - 0.015).abs() < 1e-12);
        assert!((sample.offset_s - 2.5).abs() < 1e-12);
        assert!((sample.local_midpoint_s - 10.020).abs() < 1e-12);
        assert!((sample.remote_midpoint_s - 12.520).abs() < 1e-12);
    }

    #[test]
    fn test_exchange_and_config_validation_errors() {
        assert_eq!(
            TimestampExchange::new(f64::NAN, 1.0, 1.0, 2.0),
            Err(ClockSyncError::NonFiniteInput)
        );
        assert_eq!(
            TimestampExchange::new(5.0, 6.0, 6.1, 4.9),
            Err(ClockSyncError::InvalidTimestampOrder)
        );
        let neg = TimestampExchange::new(10.0, 12.0, 12.05, 10.02).unwrap();
        assert_eq!(
            compute_exchange_sample(neg),
            Err(ClockSyncError::NegativeRtt)
        );
        let bad_cfg = ClockSyncConfig {
            max_rtt_s: 0.0,
            ..ClockSyncConfig::default()
        };
        assert!(matches!(
            bad_cfg.validate(),
            Err(ClockSyncError::InvalidConfig(_))
        ));
    }

    fn make_exchange(t_local: f64, true_offset: f64, rtt: f64) -> TimestampExchange {
        let half = 0.5 * rtt;
        let t1 = t_local - half;
        let t4 = t_local + half;
        let t2 = t_local + true_offset;
        let t3 = t2;
        TimestampExchange::new(t1, t2, t3, t4).unwrap()
    }

    #[test]
    fn test_reject_outliers_filters_rtt_and_spikes() {
        let cfg = ClockSyncConfig::default();
        let samples = vec![
            compute_exchange_sample(make_exchange(1.0, 1.000, 0.02)).unwrap(),
            compute_exchange_sample(make_exchange(2.0, 1.0002, 0.02)).unwrap(),
            compute_exchange_sample(make_exchange(3.0, 0.9999, 0.02)).unwrap(),
            compute_exchange_sample(make_exchange(4.0, 1.500, 0.02)).unwrap(),
            compute_exchange_sample(make_exchange(5.0, 1.000, 0.40)).unwrap(),
        ];
        let clean = reject_outliers(&samples, cfg).unwrap();
        assert_eq!(clean.len(), 3);
        assert!(clean.iter().all(|s| (s.offset_s - 1.0).abs() < 0.001));
    }

    #[test]
    fn test_reject_outliers_keeps_exact_mad_consistency_boundary() {
        let cfg = ClockSyncConfig {
            max_rtt_s: 1.0,
            mad_sigma: 3.0,
            min_mad_floor_s: 0.0,
            ..ClockSyncConfig::default()
        };
        let offsets = [-1.0, 0.0, 0.0, 0.0, 1.0, 2.223901];
        let samples: Vec<ClockSample> = offsets
            .iter()
            .map(|&offset_s| ClockSample {
                local_midpoint_s: 0.0,
                remote_midpoint_s: 0.0,
                rtt_s: 0.01,
                one_way_delay_s: 0.005,
                offset_s,
            })
            .collect();
        let clean = reject_outliers(&samples, cfg).unwrap();
        assert_eq!(clean.len(), 6);
    }

    #[test]
    fn test_filter_drift_recovery_and_epoch_round_trip() {
        let mut filter = ClockSyncFilter::new(ClockSyncConfig::default()).unwrap();
        let skew = 50e-6;
        for i in 0..6 {
            let t = i as f64 * 10.0;
            filter
                .ingest(make_exchange(t, 5.0 + skew * t, 0.01))
                .unwrap();
        }
        assert_eq!(
            filter.ingest(make_exchange(60.0, 5.0, 0.50)),
            Err(ClockSyncError::ExcessiveRtt)
        );
        assert_eq!(
            filter.ingest(make_exchange(65.0, 8.0, 0.01)),
            Err(ClockSyncError::OutlierRejected)
        );
        let model = filter.model().unwrap();
        assert!((model.skew_ppm() - 50.0).abs() < 1e-6);
        assert!(model.rms_residual_s < 1e-12);
        let t_swarm = filter.local_to_swarm(100.0).unwrap();
        assert!((t_swarm - (105.0 + skew * 100.0)).abs() < 1e-9);
        let t_local = swarm_to_local_time(t_swarm, &model).unwrap();
        assert!((t_local - 100.0).abs() < 1e-9);
        filter.reset();
        assert_eq!(filter.sample_count(), 0);
        assert_eq!(
            filter.local_to_swarm(10.0),
            Err(ClockSyncError::InsufficientSamples)
        );
    }

    #[test]
    fn test_filter_adopts_lasting_offset_step_and_recovers_after_bad_start() {
        let mut filter = ClockSyncFilter::new(ClockSyncConfig::default()).unwrap();
        for i in 0..10 {
            filter.ingest(make_exchange(i as f64, 5.0, 0.01)).unwrap();
        }
        let mut accepted_after_step = 0;
        for i in 10..40 {
            if filter.ingest(make_exchange(i as f64, 5.5, 0.01)).is_ok() {
                accepted_after_step += 1;
            }
        }
        assert!(accepted_after_step > 0);
        assert!((filter.predict_offset(40.0).unwrap() - 5.5).abs() < 1e-6);

        let mut bad_start = ClockSyncFilter::new(ClockSyncConfig::default()).unwrap();
        for i in 0..2 {
            bad_start
                .ingest(make_exchange(i as f64, 9.0, 0.01))
                .unwrap();
        }
        for i in 2..12 {
            let _ = bad_start.ingest(make_exchange(i as f64, 1.0, 0.01));
        }
        assert!((bad_start.predict_offset(12.0).unwrap() - 1.0).abs() < 1e-6);
    }
}
