//! XOR parity-block forward error correction for lossy swarm mesh packets.

/// Errors returned by FEC encoding and single-erasure recovery.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FecError {
    EmptyBlock,
    MismatchedLength,
    InvalidMissingIndex,
    LengthMismatchWithParity,
}

/// Configuration for a fixed-size XOR parity block.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FecConfig {
    pub packet_len: usize,
}

impl FecConfig {
    /// Validate that all packets in a block match `packet_len`.
    pub fn validate_block(&self, packets: &[&[u8]]) -> Result<(), FecError> {
        if packets.is_empty() || self.packet_len == 0 {
            return Err(FecError::EmptyBlock);
        }
        if packets.iter().any(|p| p.len() != self.packet_len) {
            return Err(FecError::MismatchedLength);
        }
        Ok(())
    }
}
