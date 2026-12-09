//! Time-optimal 1D trapezoidal/triangular velocity profile generator.

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrapezoidConfig {
    pub v_max: f64,
    pub a_max: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TrapezoidError {
    InvalidDistance,
    InvalidMaxVelocity,
    InvalidMaxAcceleration,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrapezoidState {
    pub pos: f64,
    pub vel: f64,
    pub acc: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrapezoidProfile {
    pub distance: f64,
    pub sign: f64,
    pub v_peak: f64,
    pub a_max: f64,
    pub t_acc: f64,
    pub t_cruise: f64,
    pub t_total: f64,
}

pub fn validate_inputs(distance: f64, config: TrapezoidConfig) -> Result<(), TrapezoidError> {
    if !distance.is_finite() {
        return Err(TrapezoidError::InvalidDistance);
    }
    if !config.v_max.is_finite() || config.v_max <= 0.0 {
        return Err(TrapezoidError::InvalidMaxVelocity);
    }
    if !config.a_max.is_finite() || config.a_max <= 0.0 {
        return Err(TrapezoidError::InvalidMaxAcceleration);
    }
    Ok(())
}

impl TrapezoidProfile {
    pub fn new(distance: f64, config: TrapezoidConfig) -> Result<Self, TrapezoidError> {
        validate_inputs(distance, config)?;
        let sign = if distance < 0.0 { -1.0 } else { 1.0 };
        let d_abs = distance.abs();
        let d_ramp = config.v_max * config.v_max / config.a_max;
        let (v_peak, t_acc, t_cruise) = if d_abs >= d_ramp {
            let ta = config.v_max / config.a_max;
            (config.v_max, ta, (d_abs - d_ramp) / config.v_max)
        } else {
            let vp = (config.a_max * d_abs).sqrt();
            (vp, vp / config.a_max, 0.0)
        };
        let t_total = 2.0 * t_acc + t_cruise;
        Ok(Self {
            distance,
            sign,
            v_peak,
            a_max: config.a_max,
            t_acc,
            t_cruise,
            t_total,
        })
    }

    pub fn evaluate(&self, t: f64) -> TrapezoidState {
        if !t.is_finite() || t <= 0.0 || self.t_total == 0.0 {
            return TrapezoidState {
                pos: 0.0,
                vel: 0.0,
                acc: 0.0,
            };
        }
        if t >= self.t_total {
            return TrapezoidState {
                pos: self.distance,
                vel: 0.0,
                acc: 0.0,
            };
        }
        if t < self.t_acc {
            return TrapezoidState {
                pos: self.sign * 0.5 * self.a_max * t * t,
                vel: self.sign * self.a_max * t,
                acc: self.sign * self.a_max,
            };
        }
        if t < self.t_acc + self.t_cruise {
            let dt = t - self.t_acc;
            let p_acc = 0.5 * self.a_max * self.t_acc * self.t_acc;
            return TrapezoidState {
                pos: self.sign * (p_acc + self.v_peak * dt),
                vel: self.sign * self.v_peak,
                acc: 0.0,
            };
        }
        let rem = self.t_total - t;
        TrapezoidState {
            pos: self.distance - self.sign * 0.5 * self.a_max * rem * rem,
            vel: self.sign * self.a_max * rem,
            acc: -self.sign * self.a_max,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn approx(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-9
    }

    #[test]
    fn rejects_invalid_inputs() {
        let ok = TrapezoidConfig {
            v_max: 2.0,
            a_max: 1.0,
        };
        assert_eq!(
            TrapezoidProfile::new(f64::NAN, ok),
            Err(TrapezoidError::InvalidDistance)
        );
        assert_eq!(
            TrapezoidProfile::new(
                1.0,
                TrapezoidConfig {
                    v_max: 0.0,
                    a_max: 1.0
                }
            ),
            Err(TrapezoidError::InvalidMaxVelocity)
        );
        assert_eq!(
            TrapezoidProfile::new(
                1.0,
                TrapezoidConfig {
                    v_max: 1.0,
                    a_max: f64::INFINITY
                }
            ),
            Err(TrapezoidError::InvalidMaxAcceleration)
        );
    }

    #[test]
    fn trapezoidal_profile_phases() {
        let p = TrapezoidProfile::new(
            10.0,
            TrapezoidConfig {
                v_max: 2.0,
                a_max: 2.0,
            },
        )
        .unwrap();
        assert!(approx(p.t_acc, 1.0) && approx(p.t_cruise, 4.0) && approx(p.t_total, 6.0));
        assert_eq!(
            p.evaluate(0.5),
            TrapezoidState {
                pos: 0.25,
                vel: 1.0,
                acc: 2.0
            }
        );
        assert_eq!(
            p.evaluate(3.0),
            TrapezoidState {
                pos: 5.0,
                vel: 2.0,
                acc: 0.0
            }
        );
        assert_eq!(
            p.evaluate(5.5),
            TrapezoidState {
                pos: 9.75,
                vel: 1.0,
                acc: -2.0
            }
        );
        assert_eq!(
            p.evaluate(10.0),
            TrapezoidState {
                pos: 10.0,
                vel: 0.0,
                acc: 0.0
            }
        );
    }

    #[test]
    fn triangular_and_negative_and_zero() {
        let tri = TrapezoidProfile::new(
            2.0,
            TrapezoidConfig {
                v_max: 10.0,
                a_max: 2.0,
            },
        )
        .unwrap();
        assert!(approx(tri.t_cruise, 0.0) && approx(tri.v_peak, 2.0) && approx(tri.t_total, 2.0));
        assert!(approx(tri.evaluate(1.0).pos, 1.0) && approx(tri.evaluate(1.0).vel, 2.0));
        let neg = TrapezoidProfile::new(
            -10.0,
            TrapezoidConfig {
                v_max: 2.0,
                a_max: 2.0,
            },
        )
        .unwrap();
        assert_eq!(
            neg.evaluate(3.0),
            TrapezoidState {
                pos: -5.0,
                vel: -2.0,
                acc: 0.0
            }
        );
        let zero = TrapezoidProfile::new(
            0.0,
            TrapezoidConfig {
                v_max: 2.0,
                a_max: 2.0,
            },
        )
        .unwrap();
        assert_eq!(
            zero.evaluate(1.0),
            TrapezoidState {
                pos: 0.0,
                vel: 0.0,
                acc: 0.0
            }
        );
    }
}
