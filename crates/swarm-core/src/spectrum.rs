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
        let ch = Self {
            id,
            center_freq_mhz,
            bandwidth_mhz,
            noise_floor_dbm,
        };
        if !ch.is_valid() {
            return Err(SpectrumError::InvalidChannel);
        }
        Ok(ch)
    }

    /// Returns true if all channel parameters are finite and in valid ranges.
    fn is_valid(&self) -> bool {
        self.center_freq_mhz.is_finite()
            && self.center_freq_mhz > 0.0
            && self.bandwidth_mhz.is_finite()
            && self.bandwidth_mhz > 0.0
            && self.noise_floor_dbm.is_finite()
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
        let target = self
            .channels
            .get(&channel_id)
            .filter(|ch| ch.is_valid())
            .ok_or(SpectrumError::InvalidChannel)?;
        let busy = self.allocations.iter().any(|(&other_node, &other_ch)| {
            other_node != node_id
                && self
                    .channels
                    .get(&other_ch)
                    .is_some_and(|c| c.overlaps(target))
        });
        if busy {
            return Err(SpectrumError::ChannelBusy);
        }
        self.allocations.insert(node_id, channel_id);
        Ok(())
    }

    /// Releases the channel held by a node.
    pub fn release(&mut self, node_id: u32) -> Result<u16, SpectrumError> {
        self.allocations
            .remove(&node_id)
            .ok_or(SpectrumError::NotAllocated)
    }

    /// Computes SNR in dB for a given signal power on a channel.
    pub fn channel_snr_db(&self, channel_id: u16, signal_dbm: f64) -> Result<f64, SpectrumError> {
        if !signal_dbm.is_finite() {
            return Err(SpectrumError::InvalidChannel);
        }
        let ch = self
            .channels
            .get(&channel_id)
            .filter(|ch| ch.is_valid())
            .ok_or(SpectrumError::InvalidChannel)?;
        Ok(signal_dbm - ch.noise_floor_dbm)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_invalid_channel() {
        assert_eq!(
            SpectrumChannel::new(1, 0.0, 20.0, -95.0),
            Err(SpectrumError::InvalidChannel)
        );
        assert_eq!(
            SpectrumChannel::new(1, 2412.0, -5.0, -95.0),
            Err(SpectrumError::InvalidChannel)
        );
    }

    #[test]
    fn allocates_non_overlapping_and_rejects_overlap() {
        let mut alloc = SpectrumAllocator::new();
        let ch1 = SpectrumChannel::new(1, 2412.0, 20.0, -95.0).unwrap();
        let ch2 = SpectrumChannel::new(2, 2417.0, 20.0, -95.0).unwrap();
        let ch6 = SpectrumChannel::new(6, 2437.0, 20.0, -95.0).unwrap();
        alloc.register_channel(ch1);
        alloc.register_channel(ch2);
        alloc.register_channel(ch6);

        assert_eq!(alloc.allocate(10, 1), Ok(()));
        assert_eq!(alloc.allocate(20, 2), Err(SpectrumError::ChannelBusy));
        assert_eq!(alloc.allocate(20, 6), Ok(()));
    }

    #[test]
    fn releases_and_computes_snr() {
        let mut alloc = SpectrumAllocator::new();
        let ch = SpectrumChannel::new(1, 5180.0, 20.0, -92.0).unwrap();
        alloc.register_channel(ch);
        alloc.allocate(1, 1).unwrap();
        assert_eq!(alloc.release(1), Ok(1));
        assert_eq!(alloc.release(1), Err(SpectrumError::NotAllocated));
        assert_eq!(alloc.channel_snr_db(1, -62.0), Ok(30.0));
    }

    #[test]
    fn rejects_non_finite_channel_fields_and_struct_literal() {
        for &(freq, bw, noise) in &[
            (f64::NAN, 20.0, -95.0),
            (f64::INFINITY, 20.0, -95.0),
            (2412.0, f64::NAN, -95.0),
            (2412.0, f64::INFINITY, -95.0),
            (2412.0, 20.0, f64::NAN),
            (2412.0, 20.0, f64::INFINITY),
        ] {
            assert_eq!(
                SpectrumChannel::new(1, freq, bw, noise),
                Err(SpectrumError::InvalidChannel)
            );
        }

        let mut alloc = SpectrumAllocator::new();
        alloc.register_channel(SpectrumChannel {
            id: 1,
            center_freq_mhz: 2412.0,
            bandwidth_mhz: f64::NAN,
            noise_floor_dbm: -95.0,
        });
        assert_eq!(alloc.allocate(10, 1), Err(SpectrumError::InvalidChannel));
        assert_eq!(
            alloc.channel_snr_db(1, -62.0),
            Err(SpectrumError::InvalidChannel)
        );
    }

    #[test]
    fn rejects_non_finite_signal_dbm_in_channel_snr() {
        let mut alloc = SpectrumAllocator::new();
        let ch = SpectrumChannel::new(1, 2412.0, 20.0, -95.0).unwrap();
        alloc.register_channel(ch);

        for signal in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert_eq!(
                alloc.channel_snr_db(1, signal),
                Err(SpectrumError::InvalidChannel)
            );
        }
    }
}
