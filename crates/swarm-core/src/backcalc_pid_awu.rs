//! PID controller with back-calculation anti-windup and derivative-on-measurement.

/// Configuration parameters for [`BackcalcPidAwu`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PidConfig {
    pub kp: f64,
    pub ki: f64,
    pub kd: f64,
    pub kaw: f64,
    pub out_min: f64,
    pub out_max: f64,
}

/// PID controller with back-calculation tracking anti-windup.
#[derive(Debug, Clone)]
pub struct BackcalcPidAwu {
    cfg: PidConfig,
    integral: f64,
    prev_meas: Option<f64>,
}

impl BackcalcPidAwu {
    /// Creates a new controller after validating configuration bounds and finiteness.
    pub fn new(cfg: PidConfig) -> Result<Self, &'static str> {
        let vals = [cfg.kp, cfg.ki, cfg.kd, cfg.kaw, cfg.out_min, cfg.out_max];
        if vals.iter().any(|v| !v.is_finite()) {
            return Err("pid config values must be finite");
        }
        if cfg.out_min >= cfg.out_max {
            return Err("out_min must be strictly less than out_max");
        }
        if cfg.kaw < 0.0 {
            return Err("kaw must be non-negative");
        }
        Ok(Self {
            cfg,
            integral: 0.0,
            prev_meas: None,
        })
    }

    /// Resets internal integrator and derivative measurement state.
    pub fn reset(&mut self) {
        self.integral = 0.0;
        self.prev_meas = None;
    }
}
