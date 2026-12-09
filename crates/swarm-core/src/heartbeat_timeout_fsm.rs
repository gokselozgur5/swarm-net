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

impl HeartbeatTimeoutFsm {
    pub fn new(config: HeartbeatTimeoutConfig, now_s: f64) -> Result<Self, &'static str> {
        if !now_s.is_finite() {
            return Err("now_s must be finite");
        }
        Ok(Self {
            config,
            state: LinkState::Healthy,
            last_heartbeat_s: now_s,
            recovery_hits: 0,
            lost_since_s: None,
        })
    }

    pub fn on_heartbeat(&mut self, now_s: f64) -> Result<LinkState, &'static str> {
        if !now_s.is_finite() || now_s < self.last_heartbeat_s {
            return Err("now_s must be finite and monotonic");
        }
        self.last_heartbeat_s = now_s;
        if self.state != LinkState::Healthy {
            self.recovery_hits += 1;
            if self.recovery_hits >= self.config.recovery_count {
                self.state = LinkState::Healthy;
                self.recovery_hits = 0;
                self.lost_since_s = None;
            }
        }
        Ok(self.state)
    }

    pub fn tick(&mut self, now_s: f64) -> Result<LinkState, &'static str> {
        if !now_s.is_finite() || now_s < self.last_heartbeat_s {
            return Err("now_s must be finite and monotonic");
        }
        let elapsed = now_s - self.last_heartbeat_s;
        if elapsed >= self.config.lost_timeout_s {
            if self.state != LinkState::Lost {
                self.lost_since_s = Some(self.last_heartbeat_s + self.config.lost_timeout_s);
            }
            self.state = LinkState::Lost;
            self.recovery_hits = 0;
        } else if elapsed >= self.config.degraded_timeout_s && self.state == LinkState::Healthy {
            self.state = LinkState::Degraded;
        }
        Ok(self.state)
    }

    pub fn state(&self) -> LinkState {
        self.state
    }

    pub fn lost_duration_s(&self, now_s: f64) -> f64 {
        match self.lost_since_s {
            Some(since) if now_s.is_finite() && now_s >= since => now_s - since,
            _ => 0.0,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_invalid_config() {
        assert!(HeartbeatTimeoutConfig::new(0.0, 2.0, 2).is_err());
        assert!(HeartbeatTimeoutConfig::new(f64::NAN, 2.0, 2).is_err());
        assert!(HeartbeatTimeoutConfig::new(1.0, 1.0, 2).is_err());
        assert!(HeartbeatTimeoutConfig::new(1.0, f64::INFINITY, 2).is_err());
        assert!(HeartbeatTimeoutConfig::new(1.0, 2.0, 0).is_err());
    }

    #[test]
    fn transitions_degraded_lost_and_hysteresis_recovery() {
        let cfg = HeartbeatTimeoutConfig::new(1.0, 3.0, 2).unwrap();
        let mut fsm = HeartbeatTimeoutFsm::new(cfg, 10.0).unwrap();
        assert_eq!(fsm.state(), LinkState::Healthy);
        assert_eq!(fsm.tick(11.0).unwrap(), LinkState::Degraded);
        assert_eq!(fsm.tick(13.5).unwrap(), LinkState::Lost);
        assert!((fsm.lost_duration_s(14.5) - 1.5).abs() < 1e-9);
        assert_eq!(fsm.on_heartbeat(14.5).unwrap(), LinkState::Lost);
        assert_eq!(fsm.on_heartbeat(15.0).unwrap(), LinkState::Healthy);
        assert_eq!(fsm.lost_duration_s(15.0), 0.0);
    }

    #[test]
    fn rejects_non_monotonic_or_non_finite_time() {
        let cfg = HeartbeatTimeoutConfig::new(1.0, 3.0, 2).unwrap();
        let mut fsm = HeartbeatTimeoutFsm::new(cfg, 10.0).unwrap();
        assert!(fsm.tick(9.5).is_err());
        assert!(fsm.on_heartbeat(f64::NAN).is_err());
    }
}
