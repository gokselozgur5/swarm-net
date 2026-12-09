//! Predictive failover analysis for battery, RSSI, and packet-loss trends.

use std::collections::VecDeque;

/// A single telemetry sample for predictive failover evaluation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HealthSample {
    pub timestamp_s: f64,
    pub battery_pct: f64,
    pub rssi_dbm: f64,
    pub packet_loss_pct: f64,
}

/// Thresholds and window configuration for predictive failover.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FailoverConfig {
    pub window_size: usize,
    pub min_battery_pct: f64,
    pub min_rssi_dbm: f64,
    pub max_packet_loss_pct: f64,
    pub horizon_s: f64,
}

impl Default for FailoverConfig {
    fn default() -> Self {
        Self {
            window_size: 8,
            min_battery_pct: 15.0,
            min_rssi_dbm: -85.0,
            max_packet_loss_pct: 25.0,
            horizon_s: 30.0,
        }
    }
}

/// Predicted risk level for a monitored node.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RiskLevel {
    Nominal,
    Degrading,
    Critical,
}

/// Output of predictive trend evaluation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FailoverPrediction {
    pub risk: RiskLevel,
    pub should_failover: bool,
    pub battery_slope_per_s: f64,
    pub rssi_slope_per_s: f64,
    pub packet_loss_slope_per_s: f64,
}

/// Sliding-window predictor for node health and failover readiness.
#[derive(Debug, Clone)]
pub struct PredictiveFailover {
    config: FailoverConfig,
    samples: VecDeque<HealthSample>,
}

impl PredictiveFailover {
    /// Creates a new predictor with the given configuration.
    pub fn new(config: FailoverConfig) -> Self {
        Self {
            config,
            samples: VecDeque::with_capacity(config.window_size.max(2)),
        }
    }

    /// Pushes a new telemetry sample, evicting the oldest if the window is full.
    pub fn push_sample(&mut self, sample: HealthSample) {
        if !sample.timestamp_s.is_finite()
            || !sample.battery_pct.is_finite()
            || !sample.rssi_dbm.is_finite()
            || !sample.packet_loss_pct.is_finite()
        {
            return;
        }
        let cap = self.config.window_size.max(2);
        if self.samples.len() >= cap {
            self.samples.pop_front();
        }
        self.samples.push_back(sample);
    }

    /// Returns the number of samples currently in the window.
    pub fn sample_count(&self) -> usize {
        self.samples.len()
    }
}

fn linear_slope<'a, I>(points: I) -> f64
where
    I: Iterator<Item = (f64, f64)> + Clone,
{
    let count = points.clone().count() as f64;
    if count < 2.0 {
        return 0.0;
    }
    let (sum_x, sum_y) = points
        .clone()
        .fold((0.0, 0.0), |(ax, ay), (x, y)| (ax + x, ay + y));
    let (mean_x, mean_y) = (sum_x / count, sum_y / count);
    let (num, den) = points.fold((0.0, 0.0), |(n, d), (x, y)| {
        let dx = x - mean_x;
        (n + dx * (y - mean_y), d + dx * dx)
    });
    if den.abs() < 1e-9 {
        0.0
    } else {
        num / den
    }
}

impl PredictiveFailover {
    /// Evaluates current and projected metrics over the configured horizon.
    pub fn evaluate(&self) -> FailoverPrediction {
        let Some(latest) = self.samples.back() else {
            return FailoverPrediction {
                risk: RiskLevel::Nominal,
                should_failover: false,
                battery_slope_per_s: 0.0,
                rssi_slope_per_s: 0.0,
                packet_loss_slope_per_s: 0.0,
            };
        };
        let bat_slope = linear_slope(self.samples.iter().map(|s| (s.timestamp_s, s.battery_pct)));
        let rssi_slope = linear_slope(self.samples.iter().map(|s| (s.timestamp_s, s.rssi_dbm)));
        let loss_slope = linear_slope(
            self.samples
                .iter()
                .map(|s| (s.timestamp_s, s.packet_loss_pct)),
        );

        let immediate_breach = latest.battery_pct <= self.config.min_battery_pct
            || latest.rssi_dbm <= self.config.min_rssi_dbm
            || latest.packet_loss_pct >= self.config.max_packet_loss_pct;

        let h = self.config.horizon_s;
        let projected_breach = (latest.battery_pct + bat_slope * h) <= self.config.min_battery_pct
            || (latest.rssi_dbm + rssi_slope * h) <= self.config.min_rssi_dbm
            || (latest.packet_loss_pct + loss_slope * h) >= self.config.max_packet_loss_pct;

        let risk = if immediate_breach {
            RiskLevel::Critical
        } else if projected_breach {
            RiskLevel::Degrading
        } else {
            RiskLevel::Nominal
        };

        FailoverPrediction {
            risk,
            should_failover: immediate_breach || projected_breach,
            battery_slope_per_s: bat_slope,
            rssi_slope_per_s: rssi_slope,
            packet_loss_slope_per_s: loss_slope,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(t: f64, bat: f64, rssi: f64, loss: f64) -> HealthSample {
        HealthSample {
            timestamp_s: t,
            battery_pct: bat,
            rssi_dbm: rssi,
            packet_loss_pct: loss,
        }
    }

    #[test]
    fn nominal_when_stable() {
        let mut p = PredictiveFailover::new(FailoverConfig::default());
        p.push_sample(sample(0.0, 90.0, -60.0, 1.0));
        p.push_sample(sample(10.0, 89.5, -61.0, 1.0));
        let pred = p.evaluate();
        assert_eq!(pred.risk, RiskLevel::Nominal);
        assert!(!pred.should_failover);
    }

    #[test]
    fn predicts_degrading_on_battery_drain_trend() {
        let mut p = PredictiveFailover::new(FailoverConfig::default());
        p.push_sample(sample(0.0, 40.0, -65.0, 2.0));
        p.push_sample(sample(10.0, 30.0, -65.0, 2.0));
        let pred = p.evaluate();
        assert_eq!(pred.risk, RiskLevel::Degrading);
        assert!(pred.should_failover);
        assert!(pred.battery_slope_per_s < -0.9);
    }

    #[test]
    fn critical_on_immediate_packet_loss_or_rssi() {
        let mut p = PredictiveFailover::new(FailoverConfig::default());
        p.push_sample(sample(0.0, 80.0, -70.0, 5.0));
        p.push_sample(sample(5.0, 79.0, -88.0, 30.0));
        let pred = p.evaluate();
        assert_eq!(pred.risk, RiskLevel::Critical);
        assert!(pred.should_failover);
    }

    #[test]
    fn ignores_non_finite_samples() {
        let mut p = PredictiveFailover::new(FailoverConfig::default());
        p.push_sample(sample(0.0, 40.0, -65.0, 2.0));
        p.push_sample(sample(10.0, 30.0, -65.0, 2.0));
        p.push_sample(sample(20.0, f64::NAN, -65.0, 2.0));
        p.push_sample(sample(f64::INFINITY, 25.0, -65.0, 2.0));
        assert_eq!(p.sample_count(), 2);
        let pred = p.evaluate();
        assert!(pred.battery_slope_per_s.is_finite());
        assert_eq!(pred.risk, RiskLevel::Degrading);
    }
}
