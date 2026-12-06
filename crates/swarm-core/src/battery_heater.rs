//! Cold-weather LiPo battery pre-heat and thermal floor guard.

/// Errors returned by battery heater configuration and telemetry validation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BatteryHeaterError {
    InvalidConfig(&'static str),
    NonFiniteInput,
    EmptyCells,
    NonPositiveDt,
}

/// Active operating mode of the cold-weather battery heater controller.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HeaterMode {
    Off,
    Preheat,
    MaintainFloor,
    ThermalHold,
    FaultCutoff,
}

/// Pre-flight thermal and voltage readiness gate status.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PreflightStatus {
    Ready,
    HeatingRequired,
    BlockedCellSpread,
    BlockedLowVoltage,
    BlockedOverTemp,
}

/// Configuration for LiPo pre-heating, floor guard, and cold derating.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BatteryHeaterConfig {
    pub target_preheat_c: f64,
    pub thermal_floor_c: f64,
    pub hysteresis_c: f64,
    pub max_temp_cutoff_c: f64,
    pub min_flight_temp_c: f64,
    pub derate_start_temp_c: f64,
    pub derate_floor_temp_c: f64,
    pub min_derating_factor: f64,
    pub max_cell_temp_spread_c: f64,
    pub min_preflight_cell_v: f64,
    pub kp_duty: f64,
    pub ki_duty: f64,
    pub heater_power_w: f64,
}

impl Default for BatteryHeaterConfig {
    fn default() -> Self {
        Self {
            target_preheat_c: 20.0,
            thermal_floor_c: 10.0,
            hysteresis_c: 1.5,
            max_temp_cutoff_c: 45.0,
            min_flight_temp_c: 15.0,
            derate_start_temp_c: 15.0,
            derate_floor_temp_c: -10.0,
            min_derating_factor: 0.25,
            max_cell_temp_spread_c: 6.0,
            min_preflight_cell_v: 3.50,
            kp_duty: 0.15,
            ki_duty: 0.02,
            heater_power_w: 40.0,
        }
    }
}

impl BatteryHeaterConfig {
    /// Validates threshold ordering, gains, and positive physical limits.
    pub fn validate(&self) -> Result<(), BatteryHeaterError> {
        let fields = [
            self.target_preheat_c,
            self.thermal_floor_c,
            self.hysteresis_c,
            self.max_temp_cutoff_c,
            self.min_flight_temp_c,
            self.derate_start_temp_c,
            self.derate_floor_temp_c,
            self.min_derating_factor,
            self.max_cell_temp_spread_c,
            self.min_preflight_cell_v,
            self.kp_duty,
            self.ki_duty,
            self.heater_power_w,
        ];
        if fields.iter().any(|v| !v.is_finite()) {
            return Err(BatteryHeaterError::InvalidConfig(
                "config fields must be finite",
            ));
        }
        if self.hysteresis_c <= 0.0
            || self.kp_duty < 0.0
            || self.ki_duty < 0.0
            || self.heater_power_w <= 0.0
        {
            return Err(BatteryHeaterError::InvalidConfig(
                "invalid hysteresis, gain, or power",
            ));
        }
        if self.thermal_floor_c >= self.target_preheat_c
            || self.target_preheat_c >= self.max_temp_cutoff_c
            || self.min_flight_temp_c > self.target_preheat_c
        {
            return Err(BatteryHeaterError::InvalidConfig(
                "invalid temperature threshold ordering",
            ));
        }
        if self.derate_floor_temp_c >= self.derate_start_temp_c
            || self.min_derating_factor <= 0.0
            || self.min_derating_factor > 1.0
        {
            return Err(BatteryHeaterError::InvalidConfig(
                "invalid derating curve bounds",
            ));
        }
        if self.max_cell_temp_spread_c <= 0.0 || self.min_preflight_cell_v <= 0.0 {
            return Err(BatteryHeaterError::InvalidConfig(
                "spread and min cell voltage must be positive",
            ));
        }
        Ok(())
    }
}

/// Input telemetry sample for battery heater and readiness evaluation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BatteryPackSample<'a> {
    pub cell_temps_c: &'a [f64],
    pub min_cell_v: f64,
    pub in_flight: bool,
    pub dt_s: f64,
}

/// Output of the pre-flight thermal and voltage readiness gate.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PreflightGate {
    pub status: PreflightStatus,
    pub arming_allowed: bool,
    pub min_temp_c: f64,
    pub temp_spread_c: f64,
    pub min_cell_v: f64,
}

/// Output command emitted by a battery heater control step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HeaterCommand {
    pub mode: HeaterMode,
    pub duty_cycle: f64,
    pub heater_power_w: f64,
    pub derating_factor: f64,
    pub preflight: PreflightGate,
}

/// Computes minimum, maximum, and spread across cell temperatures in Celsius.
pub fn summarize_cell_temps(cell_temps_c: &[f64]) -> Result<(f64, f64, f64), BatteryHeaterError> {
    if cell_temps_c.is_empty() {
        return Err(BatteryHeaterError::EmptyCells);
    }
    let mut min_t = f64::INFINITY;
    let mut max_t = f64::NEG_INFINITY;
    for &t in cell_temps_c {
        if !t.is_finite() {
            return Err(BatteryHeaterError::NonFiniteInput);
        }
        min_t = min_t.min(t);
        max_t = max_t.max(t);
    }
    Ok((min_t, max_t, max_t - min_t))
}

/// Computes the low-temperature power derating factor in `[min_derating_factor, 1.0]`.
pub fn compute_low_temp_derating(
    min_temp_c: f64,
    cfg: &BatteryHeaterConfig,
) -> Result<f64, BatteryHeaterError> {
    cfg.validate()?;
    if !min_temp_c.is_finite() {
        return Err(BatteryHeaterError::NonFiniteInput);
    }
    if min_temp_c >= cfg.derate_start_temp_c {
        return Ok(1.0);
    }
    if min_temp_c <= cfg.derate_floor_temp_c {
        return Ok(cfg.min_derating_factor);
    }
    let ratio = (min_temp_c - cfg.derate_floor_temp_c)
        / (cfg.derate_start_temp_c - cfg.derate_floor_temp_c);
    Ok(cfg.min_derating_factor + ratio * (1.0 - cfg.min_derating_factor))
}

/// Evaluates the pre-flight readiness gate against thermal and voltage thresholds.
pub fn evaluate_preflight_gate(
    cell_temps_c: &[f64],
    min_cell_v: f64,
    cfg: &BatteryHeaterConfig,
) -> Result<PreflightGate, BatteryHeaterError> {
    cfg.validate()?;
    if !min_cell_v.is_finite() {
        return Err(BatteryHeaterError::NonFiniteInput);
    }
    let (min_temp_c, max_temp_c, temp_spread_c) = summarize_cell_temps(cell_temps_c)?;
    let status = if max_temp_c >= cfg.max_temp_cutoff_c {
        PreflightStatus::BlockedOverTemp
    } else if min_cell_v < cfg.min_preflight_cell_v {
        PreflightStatus::BlockedLowVoltage
    } else if temp_spread_c > cfg.max_cell_temp_spread_c {
        PreflightStatus::BlockedCellSpread
    } else if min_temp_c < cfg.min_flight_temp_c {
        PreflightStatus::HeatingRequired
    } else {
        PreflightStatus::Ready
    };
    Ok(PreflightGate {
        status,
        arming_allowed: status == PreflightStatus::Ready,
        min_temp_c,
        temp_spread_c,
        min_cell_v,
    })
}

/// Stateful cold-weather LiPo heater and thermal floor controller.
#[derive(Debug, Clone)]
pub struct BatteryHeaterController {
    config: BatteryHeaterConfig,
    integral_error: f64,
    active: bool,
    mode: HeaterMode,
}

impl BatteryHeaterController {
    /// Creates a new heater controller after validating configuration.
    pub fn new(config: BatteryHeaterConfig) -> Result<Self, BatteryHeaterError> {
        config.validate()?;
        Ok(Self {
            config,
            integral_error: 0.0,
            active: false,
            mode: HeaterMode::Off,
        })
    }

    /// Resets integrator state and disables active heating.
    pub fn reset(&mut self) {
        self.integral_error = 0.0;
        self.active = false;
        self.mode = HeaterMode::Off;
    }

    /// Returns the most recent heater operating mode.
    pub fn mode(&self) -> HeaterMode {
        self.mode
    }
}

impl BatteryHeaterController {
    /// Advances the heater duty controller and thermal floor guard by one step.
    pub fn step(
        &mut self,
        sample: &BatteryPackSample<'_>,
    ) -> Result<HeaterCommand, BatteryHeaterError> {
        if !sample.dt_s.is_finite() || sample.dt_s <= 0.0 {
            return Err(BatteryHeaterError::NonPositiveDt);
        }
        let preflight =
            evaluate_preflight_gate(sample.cell_temps_c, sample.min_cell_v, &self.config)?;
        let derating_factor = compute_low_temp_derating(preflight.min_temp_c, &self.config)?;
        let max_temp_c = preflight.min_temp_c + preflight.temp_spread_c;
        if max_temp_c >= self.config.max_temp_cutoff_c {
            self.reset();
            self.mode = HeaterMode::FaultCutoff;
            return Ok(HeaterCommand {
                mode: self.mode,
                duty_cycle: 0.0,
                heater_power_w: 0.0,
                derating_factor,
                preflight,
            });
        }
        let target = if sample.in_flight {
            self.config.thermal_floor_c
        } else {
            self.config.target_preheat_c
        };
        if preflight.min_temp_c < target - self.config.hysteresis_c {
            self.active = true;
        } else if preflight.min_temp_c >= target {
            self.active = false;
            self.integral_error = 0.0;
        }
        let duty_cycle = if self.active {
            let err = (target - preflight.min_temp_c).max(0.0);
            self.integral_error = (self.integral_error + err * sample.dt_s).clamp(0.0, 100.0);
            self.mode = if sample.in_flight {
                HeaterMode::MaintainFloor
            } else {
                HeaterMode::Preheat
            };
            (self.config.kp_duty * err + self.config.ki_duty * self.integral_error).clamp(0.0, 1.0)
        } else {
            self.mode = if preflight.min_temp_c >= self.config.thermal_floor_c {
                HeaterMode::ThermalHold
            } else {
                HeaterMode::Off
            };
            0.0
        };
        Ok(HeaterCommand {
            mode: self.mode,
            duty_cycle,
            heater_power_w: duty_cycle * self.config.heater_power_w,
            derating_factor,
            preflight,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_config_validation_rejects_bad_thresholds() {
        let mut cfg = BatteryHeaterConfig::default();
        assert!(cfg.validate().is_ok());

        cfg.thermal_floor_c = 25.0;
        assert!(matches!(
            cfg.validate(),
            Err(BatteryHeaterError::InvalidConfig(_))
        ));

        cfg = BatteryHeaterConfig::default();
        cfg.derate_floor_temp_c = f64::NAN;
        assert!(matches!(
            cfg.validate(),
            Err(BatteryHeaterError::InvalidConfig(_))
        ));
    }

    #[test]
    fn test_low_temp_derating_curve() {
        let cfg = BatteryHeaterConfig::default();
        assert_eq!(compute_low_temp_derating(20.0, &cfg).unwrap(), 1.0);
        assert_eq!(
            compute_low_temp_derating(-15.0, &cfg).unwrap(),
            cfg.min_derating_factor
        );

        let mid = compute_low_temp_derating(2.5, &cfg).unwrap();
        assert!((mid - 0.625).abs() < 1e-6);
        assert_eq!(
            compute_low_temp_derating(f64::INFINITY, &cfg),
            Err(BatteryHeaterError::NonFiniteInput)
        );
    }

    #[test]
    fn test_preflight_readiness_gate_conditions() {
        let cfg = BatteryHeaterConfig::default();
        let ready = evaluate_preflight_gate(&[16.0, 17.5], 3.85, &cfg).unwrap();
        assert_eq!(ready.status, PreflightStatus::Ready);
        assert!(ready.arming_allowed);

        let cold = evaluate_preflight_gate(&[5.0, 6.0], 3.85, &cfg).unwrap();
        assert_eq!(cold.status, PreflightStatus::HeatingRequired);
        assert!(!cold.arming_allowed);

        let spread = evaluate_preflight_gate(&[16.0, 24.0], 3.85, &cfg).unwrap();
        assert_eq!(spread.status, PreflightStatus::BlockedCellSpread);
        assert_eq!(
            evaluate_preflight_gate(&[18.0], 3.30, &cfg).unwrap().status,
            PreflightStatus::BlockedLowVoltage
        );
        assert_eq!(
            evaluate_preflight_gate(&[46.0], 3.90, &cfg).unwrap().status,
            PreflightStatus::BlockedOverTemp
        );
    }

    #[test]
    fn test_controller_preheat_floor_and_cutoff() {
        let cfg = BatteryHeaterConfig::default();
        let mut ctrl = BatteryHeaterController::new(cfg).unwrap();

        let pre = ctrl
            .step(&BatteryPackSample {
                cell_temps_c: &[2.0, 3.0],
                min_cell_v: 3.8,
                in_flight: false,
                dt_s: 1.0,
            })
            .unwrap();
        assert_eq!(pre.mode, HeaterMode::Preheat);
        assert!(pre.duty_cycle > 0.0 && pre.heater_power_w > 0.0);

        let flr = ctrl
            .step(&BatteryPackSample {
                cell_temps_c: &[8.0, 8.5],
                min_cell_v: 3.7,
                in_flight: true,
                dt_s: 1.0,
            })
            .unwrap();
        assert_eq!(flr.mode, HeaterMode::MaintainFloor);
        assert!(flr.derating_factor < 1.0);

        let cut = ctrl
            .step(&BatteryPackSample {
                cell_temps_c: &[45.5, 46.0],
                min_cell_v: 3.7,
                in_flight: true,
                dt_s: 1.0,
            })
            .unwrap();
        assert_eq!(cut.mode, HeaterMode::FaultCutoff);
        assert_eq!(cut.duty_cycle, 0.0);
        ctrl.reset();
        assert_eq!(ctrl.mode(), HeaterMode::Off);
    }
}
