//! Deterministic LoRa sub-GHz duty-cycle and Semtech Time-on-Air regulator.

use std::collections::VecDeque;

/// Errors returned by LoRa airtime and duty-cycle regulator operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DutyCycleError {
    InvalidSpreadingFactor,
    InvalidBandwidth,
    InvalidCodingRate,
    InvalidFrameParams,
    InvalidConfig,
    ClockRegression,
    AirtimeExceedsBudget,
}

/// LoRa spreading factor from SF7 to SF12.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(u8)]
pub enum SpreadingFactor {
    Sf7 = 7,
    Sf8 = 8,
    Sf9 = 9,
    Sf10 = 10,
    Sf11 = 11,
    Sf12 = 12,
}

impl SpreadingFactor {
    /// Converts a raw spreading factor integer (7..=12) into an enum variant.
    pub fn from_u8(sf: u8) -> Result<Self, DutyCycleError> {
        match sf {
            7 => Ok(Self::Sf7),
            8 => Ok(Self::Sf8),
            9 => Ok(Self::Sf9),
            10 => Ok(Self::Sf10),
            11 => Ok(Self::Sf11),
            12 => Ok(Self::Sf12),
            _ => Err(DutyCycleError::InvalidSpreadingFactor),
        }
    }

    /// Returns the numeric spreading factor in `7..=12`.
    pub const fn as_u8(self) -> u8 {
        self as u8
    }
}

/// Standard sub-GHz LoRa channel bandwidths.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(u32)]
pub enum LoRaBandwidth {
    Bw125kHz = 125_000,
    Bw250kHz = 250_000,
    Bw500kHz = 500_000,
}

impl LoRaBandwidth {
    /// Converts a raw bandwidth in Hz into a standard LoRa bandwidth variant.
    pub fn from_hz(hz: u32) -> Result<Self, DutyCycleError> {
        match hz {
            125_000 => Ok(Self::Bw125kHz),
            250_000 => Ok(Self::Bw250kHz),
            500_000 => Ok(Self::Bw500kHz),
            _ => Err(DutyCycleError::InvalidBandwidth),
        }
    }

    /// Returns the bandwidth in Hertz.
    pub const fn hz(self) -> u32 {
        self as u32
    }
}

/// LoRa forward error correction coding rate denominator offset (`4 / (4 + cr)`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(u8)]
pub enum CodingRate {
    Cr4_5 = 1,
    Cr4_6 = 2,
    Cr4_7 = 3,
    Cr4_8 = 4,
}

impl CodingRate {
    /// Returns the Semtech coding rate parameter `CR` in `1..=4`.
    pub const fn cr_param(self) -> u8 {
        self as u8
    }
}

/// Physical-layer frame parameters used for Semtech LoRa Time-on-Air calculation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LoRaFrameParams {
    pub sf: SpreadingFactor,
    pub bw: LoRaBandwidth,
    pub cr: CodingRate,
    pub payload_bytes: u16,
    pub preamble_symbols: u16,
    pub explicit_header: bool,
    pub crc_enabled: bool,
    pub low_data_rate_opt: Option<bool>,
}

impl Default for LoRaFrameParams {
    fn default() -> Self {
        Self {
            sf: SpreadingFactor::Sf7,
            bw: LoRaBandwidth::Bw125kHz,
            cr: CodingRate::Cr4_5,
            payload_bytes: 32,
            preamble_symbols: 8,
            explicit_header: true,
            crc_enabled: true,
            low_data_rate_opt: None,
        }
    }
}

impl LoRaFrameParams {
    /// Validates payload length (`<= 255`) and minimum preamble (`>= 6` symbols).
    pub fn validate(&self) -> Result<(), DutyCycleError> {
        if self.payload_bytes > 255 || self.preamble_symbols < 6 {
            return Err(DutyCycleError::InvalidFrameParams);
        }
        Ok(())
    }
}

/// Breakdown of Semtech LoRa frame airtime in microseconds and milliseconds.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AirtimeEstimate {
    pub symbol_duration_ms: f64,
    pub preamble_ms: f64,
    pub payload_ms: f64,
    pub total_ms: f64,
    pub total_us: u64,
    pub payload_symbols: u32,
    pub low_data_rate_opt: bool,
}

/// Computes Semtech SX126x/SX127x Time-on-Air for the given LoRa frame parameters.
pub fn estimate_airtime(params: &LoRaFrameParams) -> Result<AirtimeEstimate, DutyCycleError> {
    params.validate()?;
    let sf = params.sf.as_u8() as i32;
    let symbol_duration_ms = (1u32 << params.sf.as_u8()) as f64 * 1_000.0 / params.bw.hz() as f64;
    let ldro = params
        .low_data_rate_opt
        .unwrap_or(symbol_duration_ms >= 16.0);
    let num =
        8 * i32::from(params.payload_bytes) - 4 * sf + 28 + 16 * i32::from(params.crc_enabled)
            - 20 * i32::from(!params.explicit_header);
    let den = 4 * (sf - 2 * i32::from(ldro));
    let ceil_blocks = if num <= 0 { 0 } else { (num + den - 1) / den };
    let payload_symbols = (8 + ceil_blocks * (i32::from(params.cr.cr_param()) + 4)) as u32;
    let preamble_ms = (f64::from(params.preamble_symbols) + 4.25) * symbol_duration_ms;
    let payload_ms = f64::from(payload_symbols) * symbol_duration_ms;
    let total_ms = preamble_ms + payload_ms;
    let total_us = (total_ms * 1_000.0).round() as u64;
    Ok(AirtimeEstimate {
        symbol_duration_ms,
        preamble_ms,
        payload_ms,
        total_ms,
        total_us,
        payload_symbols,
        low_data_rate_opt: ldro,
    })
}

/// Regional sliding-window duty-cycle budget configuration.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DutyCycleConfig {
    pub duty_cycle_fraction: f64,
    pub window_ms: u64,
    pub safety_margin_us: u64,
}

impl Default for DutyCycleConfig {
    fn default() -> Self {
        Self::eu868_one_percent()
    }
}

impl DutyCycleConfig {
    /// ETSI EN 300 220 sub-band G1 1% duty-cycle over a 1-hour sliding window.
    pub const fn eu868_one_percent() -> Self {
        Self {
            duty_cycle_fraction: 0.01,
            window_ms: 3_600_000,
            safety_margin_us: 0,
        }
    }

    /// ETSI EN 300 220 sub-band G3 10% duty-cycle over a 1-hour sliding window.
    pub const fn eu868_ten_percent() -> Self {
        Self {
            duty_cycle_fraction: 0.10,
            window_ms: 3_600_000,
            safety_margin_us: 0,
        }
    }

    /// Returns the effective airtime budget in microseconds within one window.
    pub fn budget_us(&self) -> u64 {
        let raw = (self.window_ms as f64 * 1_000.0 * self.duty_cycle_fraction).floor() as u64;
        raw.saturating_sub(self.safety_margin_us)
    }

    /// Validates positive finite duty-cycle fraction, non-zero window, and usable budget.
    pub fn validate(&self) -> Result<(), DutyCycleError> {
        let valid_frac = self.duty_cycle_fraction.is_finite()
            && self.duty_cycle_fraction > 0.0
            && self.duty_cycle_fraction <= 1.0;
        if !valid_frac || self.window_ms == 0 || self.budget_us() == 0 {
            return Err(DutyCycleError::InvalidConfig);
        }
        Ok(())
    }
}

/// Recorded LoRa transmission interval within the sliding duty-cycle window.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TxRecord {
    pub start_us: u64,
    pub airtime_us: u64,
}

impl TxRecord {
    /// Returns the exclusive end timestamp in microseconds.
    pub const fn end_us(self) -> u64 {
        self.start_us.saturating_add(self.airtime_us)
    }
}

/// Transmit permission assessment and next-slot timing returned by the regulator.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TxPermit {
    pub allowed: bool,
    pub airtime_us: u64,
    pub used_us: u64,
    pub budget_us: u64,
    pub remaining_us: u64,
    pub next_available_ms: u64,
    pub wait_ms: u64,
}

/// Sliding-window LoRa sub-GHz airtime regulator and slot estimator.
#[derive(Debug, Clone)]
pub struct DutyCycleRegulator {
    config: DutyCycleConfig,
    history: VecDeque<TxRecord>,
    last_now_ms: u64,
}

impl DutyCycleRegulator {
    /// Creates a validated regulator with an empty transmission history.
    pub fn new(config: DutyCycleConfig) -> Result<Self, DutyCycleError> {
        config.validate()?;
        Ok(Self {
            config,
            history: VecDeque::new(),
            last_now_ms: 0,
        })
    }

    /// Returns the active duty-cycle configuration.
    pub const fn config(&self) -> DutyCycleConfig {
        self.config
    }

    /// Returns the number of tracked transmissions still in history.
    pub fn history_len(&self) -> usize {
        self.history.len()
    }

    fn window_bounds_us(&self, now_ms: u64) -> (u64, u64) {
        let now_us = now_ms.saturating_mul(1_000);
        let win_us = self.config.window_ms.saturating_mul(1_000);
        (now_us.saturating_sub(win_us), now_us)
    }

    /// Computes total airtime microseconds overlapping `[now_ms - window_ms, now_ms]`.
    pub fn used_airtime_us(&self, now_ms: u64) -> Result<u64, DutyCycleError> {
        if now_ms < self.last_now_ms {
            return Err(DutyCycleError::ClockRegression);
        }
        let (win_start, now_us) = self.window_bounds_us(now_ms);
        let used = self.history.iter().fold(0u64, |acc, rec| {
            if rec.start_us > now_us {
                return acc;
            }
            let active = rec.end_us().saturating_sub(rec.start_us.max(win_start));
            acc.saturating_add(active)
        });
        Ok(used)
    }

    /// Returns remaining airtime budget in microseconds at `now_ms`.
    pub fn remaining_budget_us(&self, now_ms: u64) -> Result<u64, DutyCycleError> {
        let used = self.used_airtime_us(now_ms)?;
        Ok(self.config.budget_us().saturating_sub(used))
    }

    /// Returns fraction of the duty-cycle budget currently consumed (`0.0..=1.0+`).
    pub fn utilization_ratio(&self, now_ms: u64) -> Result<f64, DutyCycleError> {
        let used = self.used_airtime_us(now_ms)?;
        Ok(used as f64 / self.config.budget_us() as f64)
    }

    /// Drops transmission records that have completely exited the sliding window.
    pub fn prune_expired(&mut self, now_ms: u64) -> Result<usize, DutyCycleError> {
        if now_ms < self.last_now_ms {
            return Err(DutyCycleError::ClockRegression);
        }
        self.last_now_ms = now_ms;
        let (win_start, _) = self.window_bounds_us(now_ms);
        let before = self.history.len();
        self.history.retain(|rec| rec.end_us() > win_start);
        Ok(before - self.history.len())
    }

    /// Records a completed or started transmission without checking budget limits.
    pub fn record_airtime(&mut self, now_ms: u64, airtime_us: u64) -> Result<(), DutyCycleError> {
        self.prune_expired(now_ms)?;
        if airtime_us > 0 {
            self.history.push_back(TxRecord {
                start_us: now_ms.saturating_mul(1_000),
                airtime_us,
            });
        }
        Ok(())
    }

    fn estimate_next_slot_ms(&self, now_ms: u64, deficit_us: u64) -> u64 {
        let (win_start, now_us) = self.window_bounds_us(now_ms);
        let win_us = self.config.window_ms.saturating_mul(1_000);
        let mut events: Vec<(u64, i32)> = Vec::with_capacity(self.history.len() * 2);
        for rec in &self.history {
            if rec.start_us <= now_us && rec.end_us() > win_start {
                events.push((rec.start_us.max(win_start), 1));
                events.push((rec.end_us(), -1));
            }
        }
        events.sort_unstable_by_key(|e| e.0);
        let (mut cur_ws, mut active, mut rem) = (win_start, 0i64, deficit_us);
        for (pos, delta) in events {
            if pos > cur_ws && active > 0 {
                let release = (pos - cur_ws).saturating_mul(active as u64);
                if release >= rem {
                    let target_ws = cur_ws + rem.div_ceil(active as u64);
                    return target_ws.saturating_add(win_us).div_ceil(1_000).max(now_ms);
                }
                rem -= release;
            }
            cur_ws = pos;
            active += i64::from(delta);
        }
        now_ms
    }

    /// Evaluates whether a packet with `airtime_us` can transmit at `now_ms`.
    pub fn evaluate_airtime(
        &self,
        now_ms: u64,
        airtime_us: u64,
    ) -> Result<TxPermit, DutyCycleError> {
        let budget_us = self.config.budget_us();
        if airtime_us > budget_us {
            return Err(DutyCycleError::AirtimeExceedsBudget);
        }
        let used_us = self.used_airtime_us(now_ms)?;
        let remaining_us = budget_us.saturating_sub(used_us);
        let allowed = airtime_us <= remaining_us;
        let next_available_ms = if allowed {
            now_ms
        } else {
            self.estimate_next_slot_ms(now_ms, airtime_us - remaining_us)
        };
        let wait_ms = next_available_ms.saturating_sub(now_ms);
        Ok(TxPermit {
            allowed,
            airtime_us,
            used_us,
            budget_us,
            remaining_us,
            next_available_ms,
            wait_ms,
        })
    }

    /// Evaluates transmit permission for a LoRa frame at `now_ms`.
    pub fn evaluate_frame(
        &self,
        now_ms: u64,
        frame: &LoRaFrameParams,
    ) -> Result<TxPermit, DutyCycleError> {
        let est = estimate_airtime(frame)?;
        self.evaluate_airtime(now_ms, est.total_us)
    }

    /// Checks airtime permission and records the transmission if allowed.
    pub fn try_transmit_airtime(
        &mut self,
        now_ms: u64,
        airtime_us: u64,
    ) -> Result<TxPermit, DutyCycleError> {
        let permit = self.evaluate_airtime(now_ms, airtime_us)?;
        if permit.allowed {
            self.record_airtime(now_ms, airtime_us)?;
        }
        Ok(permit)
    }

    /// Checks frame permission and records its computed airtime if allowed.
    pub fn try_transmit_frame(
        &mut self,
        now_ms: u64,
        frame: &LoRaFrameParams,
    ) -> Result<TxPermit, DutyCycleError> {
        let est = estimate_airtime(frame)?;
        self.try_transmit_airtime(now_ms, est.total_us)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn semtech_toa_sf7_and_sf12_reference_values() {
        let sf7 = LoRaFrameParams {
            payload_bytes: 10,
            ..Default::default()
        };
        let est7 = estimate_airtime(&sf7).unwrap();
        assert_eq!(est7.payload_symbols, 28);
        assert!(!est7.low_data_rate_opt);
        assert!((est7.total_ms - 41.216).abs() < 1e-6);
        assert_eq!(est7.total_us, 41_216);

        let sf12 = LoRaFrameParams {
            sf: SpreadingFactor::Sf12,
            ..sf7
        };
        let est12 = estimate_airtime(&sf12).unwrap();
        assert_eq!(est12.payload_symbols, 18);
        assert!(est12.low_data_rate_opt);
        assert!((est12.total_ms - 991.232).abs() < 1e-6);
    }

    #[test]
    fn parameter_variants_and_validation_errors() {
        assert_eq!(
            SpreadingFactor::from_u8(6),
            Err(DutyCycleError::InvalidSpreadingFactor)
        );
        assert_eq!(
            LoRaBandwidth::from_hz(62_500),
            Err(DutyCycleError::InvalidBandwidth)
        );
        let bad_pl = LoRaFrameParams {
            payload_bytes: 256,
            ..Default::default()
        };
        assert_eq!(
            estimate_airtime(&bad_pl),
            Err(DutyCycleError::InvalidFrameParams)
        );
        let bad_pre = LoRaFrameParams {
            preamble_symbols: 5,
            ..Default::default()
        };
        assert_eq!(
            estimate_airtime(&bad_pre),
            Err(DutyCycleError::InvalidFrameParams)
        );

        let implicit = LoRaFrameParams {
            sf: SpreadingFactor::Sf9,
            bw: LoRaBandwidth::Bw500kHz,
            cr: CodingRate::Cr4_8,
            payload_bytes: 4,
            explicit_header: false,
            crc_enabled: false,
            ..Default::default()
        };
        let est = estimate_airtime(&implicit).unwrap();
        assert!(est.total_us > 0 && !est.low_data_rate_opt);
    }

    #[test]
    fn sliding_window_budget_and_next_slot_estimator() {
        let cfg = DutyCycleConfig {
            duty_cycle_fraction: 0.10,
            window_ms: 10_000,
            safety_margin_us: 0,
        };
        let mut reg = DutyCycleRegulator::new(cfg).unwrap();
        assert_eq!(reg.config().budget_us(), 1_000_000);

        let first = reg.try_transmit_airtime(1_000, 600_000).unwrap();
        assert!(first.allowed && first.remaining_us == 1_000_000);

        let denied = reg.try_transmit_airtime(2_000, 600_000).unwrap();
        assert!(!denied.allowed);
        assert_eq!(denied.used_us, 600_000);
        assert_eq!(denied.next_available_ms, 11_200);
        assert_eq!(denied.wait_ms, 9_200);

        let at_slot = reg
            .try_transmit_airtime(denied.next_available_ms, 600_000)
            .unwrap();
        assert!(at_slot.allowed);
        assert_eq!(
            reg.remaining_budget_us(denied.next_available_ms).unwrap(),
            0
        );
    }

    #[test]
    fn clock_regression_oversized_and_frame_transmit() {
        let cfg = DutyCycleConfig {
            duty_cycle_fraction: 0.01,
            window_ms: 1_000,
            safety_margin_us: 0,
        };
        let reg = DutyCycleRegulator::new(cfg).unwrap();
        assert_eq!(
            reg.evaluate_airtime(0, 20_000),
            Err(DutyCycleError::AirtimeExceedsBudget)
        );

        let frame = LoRaFrameParams {
            payload_bytes: 0,
            ..Default::default()
        };
        let est = estimate_airtime(&frame).unwrap();
        let cfg2 = DutyCycleConfig::eu868_one_percent();
        let mut reg2 = DutyCycleRegulator::new(cfg2).unwrap();
        assert!(reg2.try_transmit_frame(5_000, &frame).unwrap().allowed);
        assert!(reg2.utilization_ratio(5_000).unwrap() > 0.0);
        assert_eq!(
            reg2.used_airtime_us(4_999),
            Err(DutyCycleError::ClockRegression)
        );
        assert_eq!(
            reg2.prune_expired(5_000 + cfg2.window_ms + est.total_us / 1_000 + 1)
                .unwrap(),
            1
        );
    }
}
