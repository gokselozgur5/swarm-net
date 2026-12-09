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
}
