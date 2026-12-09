//! Triple-modular redundancy (TMR) median voter with fault isolation.

/// Configuration for the triplex sensor voter.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VoterConfig {
    pub max_deviation: f64,
    pub fault_threshold: u32,
    pub recovery_threshold: u32,
}

impl Default for VoterConfig {
    fn default() -> Self {
        Self {
            max_deviation: 2.0,
            fault_threshold: 3,
            recovery_threshold: 5,
        }
    }
}

/// Health status of a single redundant channel.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ChannelStatus {
    Healthy,
    Suspect,
    Isolated,
}

/// Output of a single voting step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VoteResult {
    pub value: f64,
    pub active_channels: usize,
    pub statuses: [ChannelStatus; 3],
}

/// Errors returned by the triplex voter.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VoterError {
    InvalidConfig,
    NoValidChannels,
}

/// Persistent triplex sensor voter state.
#[derive(Debug, Clone)]
pub struct TriplexVoter {
    config: VoterConfig,
    fault_counts: [u32; 3],
    recovery_counts: [u32; 3],
    isolated: [bool; 3],
}

impl TriplexVoter {
    /// Creates a new voter after validating configuration bounds.
    pub fn new(config: VoterConfig) -> Result<Self, VoterError> {
        if !config.max_deviation.is_finite()
            || config.max_deviation <= 0.0
            || config.fault_threshold == 0
        {
            return Err(VoterError::InvalidConfig);
        }
        Ok(Self {
            config,
            fault_counts: [0; 3],
            recovery_counts: [0; 3],
            isolated: [false; 3],
        })
    }

    /// Votes across three redundant channels and updates fault isolation state.
    pub fn vote(&mut self, samples: [f64; 3]) -> Result<VoteResult, VoterError> {
        let mut valid = [0.0_f64; 3];
        let mut n = 0usize;
        for (i, &s) in samples.iter().enumerate() {
            if !self.isolated[i] && s.is_finite() {
                valid[n] = s;
                n += 1;
            }
        }
        if n == 0 {
            return Err(VoterError::NoValidChannels);
        }
        valid[..n].sort_by(|a, b| a.total_cmp(b));
        let value = if n == 2 {
            0.5 * (valid[0] + valid[1])
        } else {
            valid[n / 2]
        };
        let mut statuses = [ChannelStatus::Healthy; 3];
        for (i, &s) in samples.iter().enumerate() {
            let ok = s.is_finite() && (s - value).abs() <= self.config.max_deviation;
            if ok {
                self.fault_counts[i] = 0;
                if self.isolated[i] {
                    self.recovery_counts[i] += 1;
                    if self.recovery_counts[i] >= self.config.recovery_threshold {
                        self.isolated[i] = false;
                        self.recovery_counts[i] = 0;
                    }
                }
            } else {
                self.recovery_counts[i] = 0;
                self.fault_counts[i] = self.fault_counts[i].saturating_add(1);
                if self.fault_counts[i] >= self.config.fault_threshold {
                    self.isolated[i] = true;
                }
            }
            statuses[i] = if self.isolated[i] {
                ChannelStatus::Isolated
            } else if self.fault_counts[i] > 0 {
                ChannelStatus::Suspect
            } else {
                ChannelStatus::Healthy
            };
        }
        Ok(VoteResult {
            value,
            active_channels: n,
            statuses,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nominal_median_and_nan_rejection() {
        let mut voter = TriplexVoter::new(VoterConfig::default()).unwrap();
        let res = voter.vote([10.0, 10.4, 9.8]).unwrap();
        assert!((res.value - 10.0).abs() < 1e-9);
        assert_eq!(res.active_channels, 3);
        let res2 = voter.vote([f64::NAN, 10.2, 10.6]).unwrap();
        assert!((res2.value - 10.4).abs() < 1e-9);
        assert_eq!(res2.statuses[0], ChannelStatus::Suspect);
    }

    #[test]
    fn fault_isolation_and_recovery() {
        let cfg = VoterConfig {
            max_deviation: 1.0,
            fault_threshold: 2,
            recovery_threshold: 2,
        };
        let mut voter = TriplexVoter::new(cfg).unwrap();
        assert!(voter.vote([10.0, 10.1, 50.0]).is_ok());
        let iso = voter.vote([10.0, 10.2, 50.0]).unwrap();
        assert_eq!(iso.statuses[2], ChannelStatus::Isolated);
        assert!(voter.vote([10.0, 10.1, 10.0]).is_ok());
        let rec = voter.vote([10.0, 10.1, 10.0]).unwrap();
        assert_eq!(rec.statuses[2], ChannelStatus::Healthy);
    }

    #[test]
    fn invalid_config_and_all_nan_error() {
        assert_eq!(
            TriplexVoter::new(VoterConfig {
                max_deviation: 0.0,
                ..Default::default()
            })
            .unwrap_err(),
            VoterError::InvalidConfig
        );
        let mut voter = TriplexVoter::new(VoterConfig::default()).unwrap();
        assert_eq!(
            voter
                .vote([f64::NAN, f64::INFINITY, f64::NEG_INFINITY])
                .unwrap_err(),
            VoterError::NoValidChannels
        );
    }
}
