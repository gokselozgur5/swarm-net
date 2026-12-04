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

/// Manages dynamic RF channel allocation and interference estimation.
#[derive(Debug, Default)]
pub struct SpectrumAllocator {
    channels: HashMap<u16, SpectrumChannel>,
    allocations: HashMap<u32, u16>,
}

impl SpectrumAllocator {
    /// Creates an empty spectrum allocator.
    pub fn new() -> Self {
        Self::default()
    }

    /// Registers a channel into the available pool.
    pub fn register_channel(&mut self, ch: SpectrumChannel) {
        self.channels.insert(ch.id, ch);
    }

    /// Allocates a non-overlapping channel to a node.
    pub fn allocate(&mut self, node_id: u32, channel_id: u16) -> Result<(), SpectrumError> {
        let target = self.channels.get(&channel_id).ok_or(SpectrumError::InvalidChannel)?;
        let busy = self.allocations.iter().any(|(&other_node, &other_ch)| {
            other_node != node_id
                && self.channels.get(&other_ch).is_some_and(|c| c.overlaps(target))
        });
        if busy {
            return Err(SpectrumError::ChannelBusy);
        }
        self.allocations.insert(node_id, channel_id);
        Ok(())
    }

    /// Releases the channel held by a node.
    pub fn release(&mut self, node_id: u32) -> Result<u16, SpectrumError> {
        self.allocations.remove(&node_id).ok_or(SpectrumError::NotAllocated)
    }

    /// Computes SNR in dB for a given signal power on a channel.
    pub fn channel_snr_db(&self, channel_id: u16, signal_dbm: f64) -> Result<f64, SpectrumError> {
        let ch = self.channels.get(&channel_id).ok_or(SpectrumError::InvalidChannel)?;
        Ok(signal_dbm - ch.noise_floor_dbm)
    }
}
