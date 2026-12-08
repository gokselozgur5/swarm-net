//! Solar fixed-wing MPPT tracker, irradiance power model, and net energy balance estimator.

/// Errors returned by solar irradiance, MPPT tracking, and energy balance checks.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SolarMpptError {
    InvalidConfig(&'static str),
    NonFiniteInput,
    NegativeValue,
    OutOfRange(&'static str),
    EmptyHorizon,
}

/// Photovoltaic wing array and MPPT power-stage configuration.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SolarPanelConfig {
    pub area_m2: f64,
    pub efficiency_stc: f64,
    pub temp_coeff_per_c: f64,
    pub ref_temp_c: f64,
    pub mppt_efficiency: f64,
    pub soiling_factor: f64,
}

impl Default for SolarPanelConfig {
    fn default() -> Self {
        Self {
            area_m2: 0.45,
            efficiency_stc: 0.22,
            temp_coeff_per_c: -0.004,
            ref_temp_c: 25.0,
            mppt_efficiency: 0.96,
            soiling_factor: 0.95,
        }
    }
}

impl SolarPanelConfig {
    /// Validates photovoltaic area, efficiencies, and thermal coefficient bounds.
    pub fn validate(&self) -> Result<(), SolarMpptError> {
        let vals = [
            self.area_m2,
            self.efficiency_stc,
            self.temp_coeff_per_c,
            self.ref_temp_c,
            self.mppt_efficiency,
            self.soiling_factor,
        ];
        if vals.iter().any(|v| !v.is_finite()) {
            return Err(SolarMpptError::NonFiniteInput);
        }
        let unit_ok = |x: f64| x > 0.0 && x <= 1.0;
        if self.area_m2 <= 0.0
            || !unit_ok(self.efficiency_stc)
            || !unit_ok(self.mppt_efficiency)
            || !unit_ok(self.soiling_factor)
            || !(-0.05..=0.0).contains(&self.temp_coeff_per_c)
        {
            return Err(SolarMpptError::InvalidConfig(
                "invalid solar panel parameter",
            ));
        }
        Ok(())
    }
}

use crate::vec3::Vec3;
use std::f64::consts::FRAC_PI_2;

/// Fixed-wing airframe Euler attitude in radians (roll right+, pitch up+, yaw clockwise from North).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct WingAttitude {
    pub roll_rad: f64,
    pub pitch_rad: f64,
    pub yaw_rad: f64,
}

/// Computes the unit vector toward the sun in ENU `(east, north, up)` coordinates.
pub fn sun_unit_enu(sun_azimuth_rad: f64, sun_elevation_rad: f64) -> Result<Vec3, SolarMpptError> {
    if !sun_azimuth_rad.is_finite() || !sun_elevation_rad.is_finite() {
        return Err(SolarMpptError::NonFiniteInput);
    }
    if !(-FRAC_PI_2..=FRAC_PI_2).contains(&sun_elevation_rad) {
        return Err(SolarMpptError::OutOfRange(
            "sun elevation must be in [-pi/2, pi/2]",
        ));
    }
    let (el_sin, el_cos) = sun_elevation_rad.sin_cos();
    let (az_sin, az_cos) = sun_azimuth_rad.sin_cos();
    Ok(Vec3::new(el_cos * az_sin, el_cos * az_cos, el_sin))
}

/// Computes the upper wing solar array outward normal in ENU `(east, north, up)` coordinates.
pub fn panel_normal_enu(att: WingAttitude) -> Result<Vec3, SolarMpptError> {
    if !att.roll_rad.is_finite() || !att.pitch_rad.is_finite() || !att.yaw_rad.is_finite() {
        return Err(SolarMpptError::NonFiniteInput);
    }
    let (sr, cr) = att.roll_rad.sin_cos();
    let (sp, cp) = att.pitch_rad.sin_cos();
    let (sy, cy) = att.yaw_rad.sin_cos();
    let (nx_b, ny_b, nz_b) = (-cr * sp, sr, -cr * cp);
    let ned_n = nx_b * cy - ny_b * sy;
    let ned_e = nx_b * sy + ny_b * cy;
    Ok(Vec3::new(ned_e, ned_n, -nz_b))
}

/// Returns clamped cosine of solar incidence angle `[0.0, 1.0]`, zero below horizon or backside.
pub fn compute_incidence_cos(
    sun_azimuth_rad: f64,
    sun_elevation_rad: f64,
    att: WingAttitude,
) -> Result<f64, SolarMpptError> {
    let sun = sun_unit_enu(sun_azimuth_rad, sun_elevation_rad)?;
    if sun_elevation_rad <= 0.0 {
        return Ok(0.0);
    }
    let normal = panel_normal_enu(att)?;
    Ok(sun.dot(normal).clamp(0.0, 1.0))
}

/// Instantaneous solar irradiance and cell temperature telemetry sample.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct IrradianceSample {
    pub irradiance_w_m2: f64,
    pub sun_azimuth_rad: f64,
    pub sun_elevation_rad: f64,
    pub cell_temp_c: f64,
}

/// Breakdown of photovoltaic optical, electrical, and MPPT output power.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SolarPowerEstimate {
    pub incidence_cos: f64,
    pub temp_factor: f64,
    pub raw_optical_w: f64,
    pub array_electrical_w: f64,
    pub mppt_output_w: f64,
}

/// Estimates photovoltaic array and MPPT output power for a known incidence cosine.
pub fn estimate_solar_power_w(
    panel: &SolarPanelConfig,
    irradiance_w_m2: f64,
    incidence_cos: f64,
    cell_temp_c: f64,
) -> Result<SolarPowerEstimate, SolarMpptError> {
    panel.validate()?;
    if !irradiance_w_m2.is_finite() || !incidence_cos.is_finite() || !cell_temp_c.is_finite() {
        return Err(SolarMpptError::NonFiniteInput);
    }
    if irradiance_w_m2 < 0.0 {
        return Err(SolarMpptError::NegativeValue);
    }
    if !(0.0..=1.0).contains(&incidence_cos) {
        return Err(SolarMpptError::OutOfRange(
            "incidence_cos must be in [0, 1]",
        ));
    }
    let temp_factor =
        (1.0 + panel.temp_coeff_per_c * (cell_temp_c - panel.ref_temp_c)).clamp(0.1, 1.25);
    let raw_optical_w = irradiance_w_m2 * incidence_cos * panel.area_m2;
    let array_electrical_w =
        raw_optical_w * panel.efficiency_stc * temp_factor * panel.soiling_factor;
    let mppt_output_w = array_electrical_w * panel.mppt_efficiency;
    Ok(SolarPowerEstimate {
        incidence_cos,
        temp_factor,
        raw_optical_w,
        array_electrical_w,
        mppt_output_w,
    })
}

/// Estimates wing solar power from sun angles, irradiance, cell temperature, and airframe attitude.
pub fn estimate_wing_solar_power(
    panel: &SolarPanelConfig,
    sample: &IrradianceSample,
    att: WingAttitude,
) -> Result<SolarPowerEstimate, SolarMpptError> {
    let inc = compute_incidence_cos(sample.sun_azimuth_rad, sample.sun_elevation_rad, att)?;
    estimate_solar_power_w(panel, sample.irradiance_w_m2, inc, sample.cell_temp_c)
}

/// Configuration for adaptive Perturb-and-Observe (P&O) MPPT voltage tracking.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MpptConfig {
    pub v_min_v: f64,
    pub v_max_v: f64,
    pub step_v: f64,
    pub min_step_v: f64,
    pub max_step_v: f64,
    pub power_deadband_w: f64,
    pub adaptive_gain: f64,
}

impl Default for MpptConfig {
    fn default() -> Self {
        Self {
            v_min_v: 10.0,
            v_max_v: 36.0,
            step_v: 0.25,
            min_step_v: 0.05,
            max_step_v: 1.0,
            power_deadband_w: 0.15,
            adaptive_gain: 0.02,
        }
    }
}

impl MpptConfig {
    /// Validates voltage limits, perturbation step bounds, and deadband parameters.
    pub fn validate(&self) -> Result<(), SolarMpptError> {
        let vals = [
            self.v_min_v,
            self.v_max_v,
            self.step_v,
            self.min_step_v,
            self.max_step_v,
            self.power_deadband_w,
            self.adaptive_gain,
        ];
        if vals.iter().any(|v| !v.is_finite()) {
            return Err(SolarMpptError::NonFiniteInput);
        }
        if self.v_min_v <= 0.0
            || self.v_min_v >= self.v_max_v
            || self.min_step_v <= 0.0
            || self.min_step_v > self.step_v
            || self.step_v > self.max_step_v
            || self.power_deadband_w < 0.0
            || self.adaptive_gain < 0.0
        {
            return Err(SolarMpptError::InvalidConfig(
                "invalid MPPT tracker parameter",
            ));
        }
        Ok(())
    }
}

/// Voltage adjustment direction commanded by the P&O MPPT loop.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MpptAction {
    IncreaseVoltage,
    DecreaseVoltage,
    Hold,
}

/// Measured photovoltaic terminal voltage and current sample.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MpptSample {
    pub voltage_v: f64,
    pub current_a: f64,
}

/// Output reference voltage command and diagnostics from one MPPT step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MpptCommand {
    pub target_voltage_v: f64,
    pub measured_power_w: f64,
    pub delta_power_w: f64,
    pub delta_voltage_v: f64,
    pub action: MpptAction,
    pub converged: bool,
}

/// Stateful Perturb-and-Observe (P&O) MPPT controller for fixed-wing solar arrays.
#[derive(Debug, Clone, PartialEq)]
pub struct PerturbObserveTracker {
    config: MpptConfig,
    v_ref_v: f64,
    prev_voltage_v: Option<f64>,
    prev_power_w: Option<f64>,
    direction: f64,
}

impl PerturbObserveTracker {
    /// Creates a new tracker clamped inside configured `[v_min_v, v_max_v]` limits.
    pub fn new(config: MpptConfig, initial_voltage_v: f64) -> Result<Self, SolarMpptError> {
        config.validate()?;
        if !initial_voltage_v.is_finite() {
            return Err(SolarMpptError::NonFiniteInput);
        }
        Ok(Self {
            config,
            v_ref_v: initial_voltage_v.clamp(config.v_min_v, config.v_max_v),
            prev_voltage_v: None,
            prev_power_w: None,
            direction: 1.0,
        })
    }

    /// Returns the latest commanded reference voltage in Volts.
    pub fn reference_voltage_v(&self) -> f64 {
        self.v_ref_v
    }

    /// Clears tracking history and sets a new initial reference voltage.
    pub fn reset(&mut self, voltage_v: f64) -> Result<(), SolarMpptError> {
        if !voltage_v.is_finite() {
            return Err(SolarMpptError::NonFiniteInput);
        }
        self.v_ref_v = voltage_v.clamp(self.config.v_min_v, self.config.v_max_v);
        (self.prev_voltage_v, self.prev_power_w, self.direction) = (None, None, 1.0);
        Ok(())
    }
}

impl PerturbObserveTracker {
    /// Advances one P&O MPPT step from a voltage and current measurement sample.
    pub fn step(&mut self, sample: MpptSample) -> Result<MpptCommand, SolarMpptError> {
        if !sample.voltage_v.is_finite() || !sample.current_a.is_finite() {
            return Err(SolarMpptError::NonFiniteInput);
        }
        if sample.voltage_v < 0.0 || sample.current_a < 0.0 {
            return Err(SolarMpptError::NegativeValue);
        }
        let power_w = sample.voltage_v * sample.current_a;
        let prev = match (self.prev_voltage_v, self.prev_power_w) {
            (Some(v), Some(p)) => Some((v, p)),
            _ => None,
        };
        self.prev_voltage_v = Some(sample.voltage_v);
        self.prev_power_w = Some(power_w);
        let (dp, dv, step) = match prev {
            None => (0.0, 0.0, self.config.step_v),
            Some((pv, pp)) => {
                let (dp, dv) = (power_w - pp, sample.voltage_v - pv);
                if power_w > 0.0 && pp > 0.0 && dp.abs() <= self.config.power_deadband_w {
                    return Ok(MpptCommand {
                        target_voltage_v: self.v_ref_v,
                        measured_power_w: power_w,
                        delta_power_w: dp,
                        delta_voltage_v: dv,
                        action: MpptAction::Hold,
                        converged: true,
                    });
                }
                if dv.abs() > 1e-9 {
                    self.direction = if (dp > 0.0) == (dv > 0.0) { 1.0 } else { -1.0 };
                }
                let s = (self.config.step_v + self.config.adaptive_gain * dp.abs())
                    .clamp(self.config.min_step_v, self.config.max_step_v);
                (dp, dv, s)
            }
        };
        if power_w == 0.0 {
            // An unloaded panel has zero current at open circuit.
            self.direction = if sample.current_a == 0.0 && sample.voltage_v > self.config.v_min_v {
                -1.0
            } else {
                1.0
            };
        }
        self.v_ref_v = (sample.voltage_v + self.direction * step)
            .clamp(self.config.v_min_v, self.config.v_max_v);
        let action = if self.v_ref_v > sample.voltage_v + 1e-12 {
            MpptAction::IncreaseVoltage
        } else if self.v_ref_v < sample.voltage_v - 1e-12 {
            MpptAction::DecreaseVoltage
        } else {
            MpptAction::Hold
        };
        Ok(MpptCommand {
            target_voltage_v: self.v_ref_v,
            measured_power_w: power_w,
            delta_power_w: dp,
            delta_voltage_v: dv,
            action,
            converged: false,
        })
    }
}

/// Battery and powertrain configuration for net Wh/h energy balance forecasting.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EnergyBalanceConfig {
    pub battery_capacity_wh: f64,
    pub min_reserve_wh: f64,
    pub charge_efficiency: f64,
    pub discharge_efficiency: f64,
    pub break_even_band_w: f64,
}

impl Default for EnergyBalanceConfig {
    fn default() -> Self {
        Self {
            battery_capacity_wh: 220.0,
            min_reserve_wh: 30.0,
            charge_efficiency: 0.94,
            discharge_efficiency: 0.95,
            break_even_band_w: 1.0,
        }
    }
}

impl EnergyBalanceConfig {
    /// Validates capacity, reserve floor, efficiency bounds, and break-even band.
    pub fn validate(&self) -> Result<(), SolarMpptError> {
        let vals = [
            self.battery_capacity_wh,
            self.min_reserve_wh,
            self.charge_efficiency,
            self.discharge_efficiency,
            self.break_even_band_w,
        ];
        if vals.iter().any(|v| !v.is_finite()) {
            return Err(SolarMpptError::NonFiniteInput);
        }
        let eff_ok = |x: f64| x > 0.0 && x <= 1.0;
        if self.battery_capacity_wh <= 0.0
            || self.min_reserve_wh < 0.0
            || self.min_reserve_wh >= self.battery_capacity_wh
            || !eff_ok(self.charge_efficiency)
            || !eff_ok(self.discharge_efficiency)
            || self.break_even_band_w < 0.0
        {
            return Err(SolarMpptError::InvalidConfig(
                "invalid energy balance parameter",
            ));
        }
        Ok(())
    }
}

/// Net energy regime of a solar fixed-wing UAV.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EnergyBalanceStatus {
    SurplusCharging,
    BreakEven,
    DeficitDischarging,
    ReserveCritical,
}

/// Instantaneous net Wh/h energy balance and battery endurance forecast.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EnergyBalanceReport {
    pub solar_input_w: f64,
    pub load_power_w: f64,
    pub net_wh_per_h: f64,
    pub usable_energy_wh: f64,
    pub endurance_hours: Option<f64>,
    pub time_to_full_hours: Option<f64>,
    pub projected_wh_after_horizon: f64,
    pub status: EnergyBalanceStatus,
}

fn net_battery_rate_wh_per_h(
    cfg: &EnergyBalanceConfig,
    solar_input_w: f64,
    load_power_w: f64,
) -> f64 {
    let raw_net_w = solar_input_w - load_power_w;
    if raw_net_w >= 0.0 {
        raw_net_w * cfg.charge_efficiency
    } else {
        raw_net_w / cfg.discharge_efficiency
    }
}

/// Computes instantaneous net Wh/h balance, endurance hours, and horizon projection.
pub fn forecast_net_balance(
    cfg: &EnergyBalanceConfig,
    current_wh: f64,
    solar_input_w: f64,
    load_power_w: f64,
    horizon_hours: f64,
) -> Result<EnergyBalanceReport, SolarMpptError> {
    cfg.validate()?;
    if ![current_wh, solar_input_w, load_power_w, horizon_hours]
        .iter()
        .all(|v| v.is_finite())
    {
        return Err(SolarMpptError::NonFiniteInput);
    }
    if current_wh < 0.0 || solar_input_w < 0.0 || load_power_w < 0.0 || horizon_hours < 0.0 {
        return Err(SolarMpptError::NegativeValue);
    }
    if current_wh > cfg.battery_capacity_wh {
        return Err(SolarMpptError::OutOfRange(
            "current_wh exceeds battery capacity",
        ));
    }
    let net_wh_per_h = net_battery_rate_wh_per_h(cfg, solar_input_w, load_power_w);
    let usable_energy_wh = (current_wh - cfg.min_reserve_wh).max(0.0);
    let raw_diff = (solar_input_w - load_power_w).abs();
    let status = if current_wh <= cfg.min_reserve_wh + 1e-9 {
        EnergyBalanceStatus::ReserveCritical
    } else if raw_diff <= cfg.break_even_band_w {
        EnergyBalanceStatus::BreakEven
    } else if net_wh_per_h > 0.0 {
        EnergyBalanceStatus::SurplusCharging
    } else {
        EnergyBalanceStatus::DeficitDischarging
    };
    let endurance_hours = if net_wh_per_h < -1e-9 {
        Some(usable_energy_wh / (-net_wh_per_h))
    } else {
        None
    };
    let time_to_full_hours = if net_wh_per_h > 1e-9 && current_wh < cfg.battery_capacity_wh {
        Some((cfg.battery_capacity_wh - current_wh) / net_wh_per_h)
    } else {
        None
    };
    let projected_wh_after_horizon =
        (current_wh + net_wh_per_h * horizon_hours).clamp(0.0, cfg.battery_capacity_wh);
    Ok(EnergyBalanceReport {
        solar_input_w,
        load_power_w,
        net_wh_per_h,
        usable_energy_wh,
        endurance_hours,
        time_to_full_hours,
        projected_wh_after_horizon,
        status,
    })
}

/// One discrete forecast time slice with average solar generation and load power.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EnergySlot {
    pub dt_hours: f64,
    pub solar_input_w: f64,
    pub load_power_w: f64,
}

/// Aggregate multi-slot battery trajectory and reserve safety forecast.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HorizonForecast {
    pub final_wh: f64,
    pub min_wh: f64,
    pub max_wh: f64,
    pub mean_net_wh_per_h: f64,
    pub total_solar_wh: f64,
    pub total_load_wh: f64,
    pub reserve_breach_slot: Option<usize>,
}

/// Simulates battery state-of-energy across sequential solar/load horizon slots.
pub fn simulate_energy_horizon(
    cfg: &EnergyBalanceConfig,
    initial_wh: f64,
    slots: &[EnergySlot],
) -> Result<HorizonForecast, SolarMpptError> {
    cfg.validate()?;
    if slots.is_empty() {
        return Err(SolarMpptError::EmptyHorizon);
    }
    if !initial_wh.is_finite() {
        return Err(SolarMpptError::NonFiniteInput);
    }
    if initial_wh < 0.0 {
        return Err(SolarMpptError::NegativeValue);
    }
    if initial_wh > cfg.battery_capacity_wh {
        return Err(SolarMpptError::OutOfRange(
            "initial_wh exceeds battery capacity",
        ));
    }
    let (mut wh, mut min_wh, mut max_wh) = (initial_wh, initial_wh, initial_wh);
    let (mut total_hours, mut total_solar_wh, mut total_load_wh) = (0.0, 0.0, 0.0);
    let mut reserve_breach_slot = if wh < cfg.min_reserve_wh {
        Some(0)
    } else {
        None
    };
    for (idx, s) in slots.iter().enumerate() {
        if !s.dt_hours.is_finite() || !s.solar_input_w.is_finite() || !s.load_power_w.is_finite() {
            return Err(SolarMpptError::NonFiniteInput);
        }
        if s.dt_hours <= 0.0 {
            return Err(SolarMpptError::OutOfRange("slot dt_hours must be positive"));
        }
        if s.solar_input_w < 0.0 || s.load_power_w < 0.0 {
            return Err(SolarMpptError::NegativeValue);
        }
        let rate = net_battery_rate_wh_per_h(cfg, s.solar_input_w, s.load_power_w);
        wh = (wh + rate * s.dt_hours).clamp(0.0, cfg.battery_capacity_wh);
        min_wh = min_wh.min(wh);
        max_wh = max_wh.max(wh);
        total_hours += s.dt_hours;
        total_solar_wh += s.solar_input_w * s.dt_hours;
        total_load_wh += s.load_power_w * s.dt_hours;
        if reserve_breach_slot.is_none() && wh < cfg.min_reserve_wh {
            reserve_breach_slot = Some(idx);
        }
    }
    Ok(HorizonForecast {
        final_wh: wh,
        min_wh,
        max_wh,
        mean_net_wh_per_h: (wh - initial_wh) / total_hours,
        total_solar_wh,
        total_load_wh,
        reserve_breach_slot,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::FRAC_PI_2;

    #[test]
    fn zenith_sun_and_thermal_derating() {
        let cfg = SolarPanelConfig::default();
        let level = WingAttitude::default();
        let stc = estimate_wing_solar_power(
            &cfg,
            &IrradianceSample {
                irradiance_w_m2: 1000.0,
                sun_azimuth_rad: 0.0,
                sun_elevation_rad: FRAC_PI_2,
                cell_temp_c: 25.0,
            },
            level,
        )
        .unwrap();
        assert!((stc.incidence_cos - 1.0).abs() < 1e-9);
        assert!((stc.temp_factor - 1.0).abs() < 1e-9);
        assert!((stc.mppt_output_w - 1000.0 * 0.45 * 0.22 * 0.95 * 0.96).abs() < 1e-9);
        let hot = estimate_solar_power_w(&cfg, 1000.0, 1.0, 65.0).unwrap();
        assert!((hot.temp_factor - 0.84).abs() < 1e-9);
        assert!(hot.mppt_output_w < stc.mppt_output_w);
    }

    #[test]
    fn banking_toward_low_east_sun_increases_harvest() {
        let cfg = SolarPanelConfig::default();
        let sun = IrradianceSample {
            irradiance_w_m2: 800.0,
            sun_azimuth_rad: FRAC_PI_2,
            sun_elevation_rad: 0.35,
            cell_temp_c: 25.0,
        };
        let flat = estimate_wing_solar_power(&cfg, &sun, WingAttitude::default()).unwrap();
        let bank_right = estimate_wing_solar_power(
            &cfg,
            &sun,
            WingAttitude {
                roll_rad: 0.4,
                pitch_rad: 0.0,
                yaw_rad: 0.0,
            },
        )
        .unwrap();
        let bank_left = estimate_wing_solar_power(
            &cfg,
            &sun,
            WingAttitude {
                roll_rad: -0.4,
                pitch_rad: 0.0,
                yaw_rad: 0.0,
            },
        )
        .unwrap();
        assert!(bank_right.mppt_output_w > flat.mppt_output_w);
        assert!(flat.mppt_output_w > bank_left.mppt_output_w);
    }

    #[test]
    fn night_and_invalid_irradiance_cases() {
        let cfg = SolarPanelConfig::default();
        let night = estimate_wing_solar_power(
            &cfg,
            &IrradianceSample {
                irradiance_w_m2: 500.0,
                sun_azimuth_rad: 0.0,
                sun_elevation_rad: -0.1,
                cell_temp_c: 15.0,
            },
            WingAttitude::default(),
        )
        .unwrap();
        assert_eq!(night.mppt_output_w, 0.0);
        assert_eq!(
            estimate_solar_power_w(&cfg, -1.0, 1.0, 25.0),
            Err(SolarMpptError::NegativeValue)
        );
        assert_eq!(
            compute_incidence_cos(0.0, 2.0, WingAttitude::default()),
            Err(SolarMpptError::OutOfRange(
                "sun elevation must be in [-pi/2, pi/2]"
            ))
        );
    }

    fn pv_current(v: f64) -> f64 {
        (4.2 * (1.0 - (v / 34.0).powi(6))).max(0.0)
    }

    #[test]
    fn mppt_converges_from_below_and_above_mpp() {
        let cfg = MpptConfig {
            power_deadband_w: 0.02,
            adaptive_gain: 0.015,
            ..MpptConfig::default()
        };
        let v_mpp = 34.0 * (1.0_f64 / 7.0).powf(1.0 / 6.0);
        for start_v in [16.0, 32.5, 33.995, 34.0, 34.5, cfg.v_max_v] {
            let mut tracker = PerturbObserveTracker::new(cfg, start_v).unwrap();
            let mut v = start_v;
            for _ in 0..80 {
                let cmd = tracker
                    .step(MpptSample {
                        voltage_v: v,
                        current_a: pv_current(v),
                    })
                    .unwrap();
                assert!(cmd.measured_power_w > 0.0 || !cmd.converged);
                v = cmd.target_voltage_v;
            }
            assert!(
                (v - v_mpp).abs() < 0.8,
                "start={start_v}, v={v}, v_mpp={v_mpp}"
            );
        }
    }

    #[test]
    fn mppt_deadband_reset_and_validation() {
        let cfg = MpptConfig {
            power_deadband_w: 0.5,
            ..MpptConfig::default()
        };
        let mut tracker = PerturbObserveTracker::new(cfg, 24.0).unwrap();
        let _ = tracker
            .step(MpptSample {
                voltage_v: 24.0,
                current_a: 3.0,
            })
            .unwrap();
        let hold = tracker
            .step(MpptSample {
                voltage_v: 24.25,
                current_a: 2.97,
            })
            .unwrap();
        assert_eq!(hold.action, MpptAction::Hold);
        assert!(hold.converged);
        tracker.reset(50.0).unwrap();
        assert_eq!(tracker.reference_voltage_v(), cfg.v_max_v);
        assert_eq!(
            tracker.step(MpptSample {
                voltage_v: -1.0,
                current_a: 1.0
            }),
            Err(SolarMpptError::NegativeValue)
        );
        assert_eq!(
            tracker.step(MpptSample {
                voltage_v: f64::NAN,
                current_a: 1.0
            }),
            Err(SolarMpptError::NonFiniteInput)
        );
    }

    #[test]
    fn energy_balance_regimes_and_endurance() {
        let cfg = EnergyBalanceConfig::default();
        let surplus = forecast_net_balance(&cfg, 120.0, 140.0, 90.0, 1.0).unwrap();
        assert_eq!(surplus.status, EnergyBalanceStatus::SurplusCharging);
        assert!((surplus.net_wh_per_h - 50.0 * 0.94).abs() < 1e-9);
        assert!(surplus.endurance_hours.is_none() && surplus.time_to_full_hours.is_some());
        let even = forecast_net_balance(&cfg, 120.0, 90.5, 90.0, 1.0).unwrap();
        assert_eq!(even.status, EnergyBalanceStatus::BreakEven);
        let deficit = forecast_net_balance(&cfg, 125.0, 40.0, 135.0, 1.0).unwrap();
        assert_eq!(deficit.status, EnergyBalanceStatus::DeficitDischarging);
        assert!((deficit.net_wh_per_h - (-95.0 / 0.95)).abs() < 1e-9);
        assert!((deficit.endurance_hours.unwrap() - 0.95).abs() < 1e-9);
        let crit = forecast_net_balance(&cfg, 25.0, 30.0, 80.0, 1.0).unwrap();
        assert_eq!(crit.status, EnergyBalanceStatus::ReserveCritical);
    }

    #[test]
    fn horizon_simulation_and_error_bounds() {
        let cfg = EnergyBalanceConfig::default();
        let slots = [
            EnergySlot {
                dt_hours: 1.0,
                solar_input_w: 140.0,
                load_power_w: 90.0,
            },
            EnergySlot {
                dt_hours: 1.0,
                solar_input_w: 90.0,
                load_power_w: 90.0,
            },
            EnergySlot {
                dt_hours: 1.5,
                solar_input_w: 10.0,
                load_power_w: 105.0,
            },
        ];
        let sim = simulate_energy_horizon(&cfg, 100.0, &slots).unwrap();
        assert_eq!(sim.reserve_breach_slot, Some(2));
        assert!((sim.total_solar_wh - 245.0).abs() < 1e-9);
        assert!(sim.final_wh < cfg.min_reserve_wh);
        assert_eq!(
            simulate_energy_horizon(&cfg, 100.0, &[]),
            Err(SolarMpptError::EmptyHorizon)
        );
        assert_eq!(
            forecast_net_balance(&cfg, 300.0, 50.0, 50.0, 1.0),
            Err(SolarMpptError::OutOfRange(
                "current_wh exceeds battery capacity"
            ))
        );
    }
}
