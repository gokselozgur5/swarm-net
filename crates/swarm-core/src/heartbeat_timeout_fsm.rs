#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LinkState {
    Healthy,
    Degraded,
    Lost,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HeartbeatTimeoutConfig {
    pub degraded_timeout_s: f64,
    pub lost_timeout_s: f64,
    pub recovery_count: u32,
}

impl HeartbeatTimeoutConfig {
    pub fn new(
        degraded_timeout_s: f64,
        lost_timeout_s: f64,
        recovery_count: u32,
    ) -> Result<Self, &'static str> {
        if !degraded_timeout_s.is_finite() || degraded_timeout_s <= 0.0 {
            return Err("degraded_timeout_s must be finite and > 0");
        }
        if !lost_timeout_s.is_finite() || lost_timeout_s <= degraded_timeout_s {
            return Err("lost_timeout_s must be finite and > degraded_timeout_s");
        }
        if recovery_count == 0 {
            return Err("recovery_count must be >= 1");
        }
        Ok(Self {
            degraded_timeout_s,
            lost_timeout_s,
            recovery_count,
        })
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct HeartbeatTimeoutFsm {
    config: HeartbeatTimeoutConfig,
    state: LinkState,
    last_heartbeat_s: f64,
    recovery_hits: u32,
    lost_since_s: Option<f64>,
}
