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
