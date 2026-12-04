//! Monte Carlo mission simulation and risk estimation.

#[derive(Debug, Clone, PartialEq)]
pub enum MonteCarloError {
    ZeroTrials,
    InvalidSeed,
}

#[derive(Debug, Clone, PartialEq)]
pub struct MonteCarloConfig {
    pub num_trials: usize,
    pub seed: u64,
    pub failure_threshold: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct TrialOutcome {
    pub value: f64,
    pub failed: bool,
}

#[derive(Debug, Clone, PartialEq)]
pub struct MonteCarloSummary {
    pub trials: usize,
    pub mean: f64,
    pub std_dev: f64,
    pub min: f64,
    pub max: f64,
    pub p50: f64,
    pub p95: f64,
    pub failure_prob: f64,
}

pub struct XorShift64 {
    state: u64,
}

impl XorShift64 {
    pub fn new(seed: u64) -> Result<Self, MonteCarloError> {
        if seed == 0 {
            return Err(MonteCarloError::InvalidSeed);
        }
        Ok(Self { state: seed })
    }

    pub fn next_u64(&mut self) -> u64 {
        let mut x = self.state;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.state = x;
        x
    }

    pub fn next_f64(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / ((1u64 << 53) as f64)
    }
}
