//! Deterministic chaos fault injector for swarm-net link simulation.

/// Configuration for probabilistic fault injection on simulated links.
#[derive(Debug, Clone, PartialEq)]
pub struct FaultConfig {
    pub enabled: bool,
    pub drop_rate: f64,
    pub corrupt_rate: f64,
    pub delay_rate: f64,
    pub delay_ms: u64,
    pub seed: u64,
}

impl Default for FaultConfig {
    fn default() -> Self {
        Self {
            enabled: false,
            drop_rate: 0.0,
            corrupt_rate: 0.0,
            delay_rate: 0.0,
            delay_ms: 0,
            seed: 0x5EED_C4A0,
        }
    }
}

/// Outcome of evaluating a single packet or link event.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FaultDecision {
    Pass,
    Drop,
    Corrupt,
    Delay(u64),
}

/// Cumulative counters for injected faults.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct FaultStats {
    pub total: u64,
    pub passed: u64,
    pub dropped: u64,
    pub corrupted: u64,
    pub delayed: u64,
}

/// Deterministic PRNG-backed chaos fault injector.
#[derive(Debug, Clone)]
pub struct ChaosFaultInjector {
    config: FaultConfig,
    state: u64,
    stats: FaultStats,
}

impl ChaosFaultInjector {
    /// Creates a new injector with the given configuration.
    pub fn new(config: FaultConfig) -> Self {
        let mixed = splitmix64(config.seed);
        let state = if mixed == 0 { 1 } else { mixed };
        Self {
            config,
            state,
            stats: FaultStats::default(),
        }
    }

    /// Evaluates the next event and returns the fault decision.
    pub fn next_decision(&mut self) -> FaultDecision {
        self.stats.total += 1;
        if !self.config.enabled {
            self.stats.passed += 1;
            return FaultDecision::Pass;
        }
        let roll = self.next_f64();
        let drop_t = sanitize_rate(self.config.drop_rate);
        let corrupt_t = (drop_t + sanitize_rate(self.config.corrupt_rate)).min(1.0);
        let delay_t = (corrupt_t + sanitize_rate(self.config.delay_rate)).min(1.0);
        if roll < drop_t {
            self.stats.dropped += 1;
            FaultDecision::Drop
        } else if roll < corrupt_t {
            self.stats.corrupted += 1;
            FaultDecision::Corrupt
        } else if roll < delay_t {
            self.stats.delayed += 1;
            FaultDecision::Delay(self.config.delay_ms)
        } else {
            self.stats.passed += 1;
            FaultDecision::Pass
        }
    }

    pub fn stats(&self) -> FaultStats {
        self.stats
    }

    fn next_f64(&mut self) -> f64 {
        self.state ^= self.state << 13;
        self.state ^= self.state >> 7;
        self.state ^= self.state << 17;
        (self.state >> 11) as f64 / (1u64 << 53) as f64
    }
}

fn sanitize_rate(rate: f64) -> f64 {
    if rate.is_nan() {
        0.0
    } else {
        rate.clamp(0.0, 1.0)
    }
}

fn splitmix64(mut x: u64) -> u64 {
    x = x.wrapping_add(0x9e37_79b9_7f4a_7c15);
    x = (x ^ (x >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    x ^ (x >> 31)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn disabled_injector_always_passes() {
        let mut inj = ChaosFaultInjector::new(FaultConfig {
            drop_rate: 1.0,
            ..Default::default()
        });
        for _ in 0..20 {
            assert_eq!(inj.next_decision(), FaultDecision::Pass);
        }
        assert_eq!(inj.stats().passed, 20);
        assert_eq!(inj.stats().dropped, 0);
    }

    #[test]
    fn deterministic_replay_matches_sequence() {
        let cfg = FaultConfig {
            enabled: true,
            drop_rate: 0.3,
            corrupt_rate: 0.2,
            delay_rate: 0.2,
            delay_ms: 45,
            seed: 42,
        };
        let mut a = ChaosFaultInjector::new(cfg.clone());
        let mut b = ChaosFaultInjector::new(cfg);
        let seq_a: Vec<_> = (0..50).map(|_| a.next_decision()).collect();
        let seq_b: Vec<_> = (0..50).map(|_| b.next_decision()).collect();
        assert_eq!(seq_a, seq_b);
    }

    #[test]
    fn full_drop_rate_drops_all() {
        let mut inj = ChaosFaultInjector::new(FaultConfig {
            enabled: true,
            drop_rate: 1.0,
            seed: 99,
            ..Default::default()
        });
        for _ in 0..10 {
            assert_eq!(inj.next_decision(), FaultDecision::Drop);
        }
        assert_eq!(inj.stats().dropped, 10);
    }

    #[test]
    fn small_seeds_respect_drop_rate_on_first_decision() {
        let mut first_drops = 0u64;
        for seed in 1..=10_000u64 {
            let mut inj = ChaosFaultInjector::new(FaultConfig {
                enabled: true,
                drop_rate: 0.01,
                seed,
                ..Default::default()
            });
            if inj.next_decision() == FaultDecision::Drop {
                first_drops += 1;
            }
        }
        assert!(
            (50..=150).contains(&first_drops),
            "expected ~100 first-decision drops out of 10000, got {first_drops}"
        );
    }

    #[test]
    fn full_drop_rate_never_passes_high_state_seed() {
        let mut inj = ChaosFaultInjector::new(FaultConfig {
            enabled: true,
            drop_rate: 1.0,
            seed: 0x6a2b_5165_0bc9_9dc4,
            ..Default::default()
        });
        assert_eq!(inj.next_decision(), FaultDecision::Drop);
    }

    #[test]
    fn nan_rates_are_treated_as_zero_and_pass() {
        let mut inj = ChaosFaultInjector::new(FaultConfig {
            enabled: true,
            drop_rate: f64::NAN,
            corrupt_rate: f64::NAN,
            delay_rate: f64::NAN,
            seed: 7,
            ..Default::default()
        });
        for _ in 0..10 {
            assert_eq!(inj.next_decision(), FaultDecision::Pass);
        }
        assert_eq!(inj.stats().passed, 10);
        assert_eq!(inj.stats().corrupted, 0);
    }
}
