//! RF spectrum allocation and co-channel interference modeling.

use std::collections::HashMap;

/// Errors returned by spectrum management operations.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SpectrumError {
    /// Channel frequency or bandwidth is invalid.
    InvalidChannel,
    /// Requested channel is already occupied or congested.
    ChannelBusy,
    /// Node has no allocated channel.
    NotAllocated,
}

/// An RF channel with center frequency, bandwidth, and noise floor.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SpectrumChannel {
    pub id: u16,
    pub center_freq_mhz: f64,
    pub bandwidth_mhz: f64,
    pub noise_floor_dbm: f64,
}

impl SpectrumChannel {
    /// Creates a validated RF spectrum channel.
    pub fn new(
        id: u16,
        center_freq_mhz: f64,
        bandwidth_mhz: f64,
        noise_floor_dbm: f64,
    ) -> Result<Self, SpectrumError> {
        if center_freq_mhz <= 0.0 || bandwidth_mhz <= 0.0 {
            return Err(SpectrumError::InvalidChannel);
        }
        Ok(Self { id, center_freq_mhz, bandwidth_mhz, noise_floor_dbm })
    }

    /// Returns true if two channels overlap in frequency.
    pub fn overlaps(&self, other: &Self) -> bool {
        let half_a = self.bandwidth_mhz * 0.5;
        let half_b = other.bandwidth_mhz * 0.5;
        (self.center_freq_mhz - other.center_freq_mhz).abs() < (half_a + half_b)
    }
}
