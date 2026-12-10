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

    /// Computes saturated control output with back-calculation anti-windup.
    pub fn update(&mut self, setpoint: f64, meas: f64, dt: f64) -> Result<f64, &'static str> {
        if !setpoint.is_finite() || !meas.is_finite() || !dt.is_finite() || dt <= 0.0 {
            return Err("setpoint, meas must be finite and dt must be positive");
        }
        let err = setpoint - meas;
        let p_term = self.cfg.kp * err;
        let d_term = match self.prev_meas {
            Some(prev) => -self.cfg.kd * (meas - prev) / dt,
            None => 0.0,
        };
        self.prev_meas = Some(meas);

        let i_candidate = self.integral + self.cfg.ki * err * dt;
        let u_unsat = p_term + i_candidate + d_term;
        let u_sat = u_unsat.clamp(self.cfg.out_min, self.cfg.out_max);
        self.integral = i_candidate + self.cfg.kaw * (u_sat - u_unsat) * dt;
        Ok(u_sat)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cfg() -> PidConfig {
        PidConfig {
            kp: 1.0,
            ki: 2.0,
            kd: 0.5,
            kaw: 1.5,
            out_min: -10.0,
            out_max: 10.0,
        }
    }

    #[test]
    fn rejects_invalid_config_and_inputs() {
        let mut bad = cfg();
        bad.out_min = 10.0;
        assert!(BackcalcPidAwu::new(bad).is_err());
        let mut pid = BackcalcPidAwu::new(cfg()).unwrap();
        assert!(pid.update(1.0, 0.0, 0.0).is_err());
        assert!(pid.update(f64::NAN, 0.0, 0.1).is_err());
    }

    #[test]
    fn derivative_on_measurement_avoids_setpoint_kick() {
        let mut pid = BackcalcPidAwu::new(PidConfig {
            kp: 0.0,
            ki: 0.0,
            kd: 2.0,
            ..cfg()
        })
        .unwrap();
        assert_eq!(pid.update(0.0, 1.0, 0.1).unwrap(), 0.0);
        assert_eq!(pid.update(10.0, 1.0, 0.1).unwrap(), 0.0);
    }

    #[test]
    fn backcalc_prevents_windup_and_reset_clears() {
        let mut pid = BackcalcPidAwu::new(cfg()).unwrap();
        for _ in 0..50 {
            assert_eq!(pid.update(100.0, 0.0, 0.1).unwrap(), 10.0);
        }
        assert!(pid.integral < 50.0);
        pid.reset();
        assert_eq!(pid.integral, 0.0);
        assert!(pid.prev_meas.is_none());
    }
}
