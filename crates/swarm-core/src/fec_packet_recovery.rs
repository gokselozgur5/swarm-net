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

    /// Encode a single XOR parity packet across all data packets in the block.
    pub fn encode_parity(&self, packets: &[&[u8]]) -> Result<Vec<u8>, FecError> {
        self.validate_block(packets)?;
        let mut parity = vec![0u8; self.packet_len];
        for pkt in packets {
            xor_into(&mut parity, pkt);
        }
        Ok(parity)
    }

    /// Recover a single missing packet given the remaining packets and parity.
    pub fn recover_packet(
        &self,
        packets: &[Option<&[u8]>],
        parity: &[u8],
    ) -> Result<(usize, Vec<u8>), FecError> {
        if packets.is_empty() || self.packet_len == 0 {
            return Err(FecError::EmptyBlock);
        }
        if parity.len() != self.packet_len {
            return Err(FecError::LengthMismatchWithParity);
        }
        let mut missing_idx = None;
        let mut recovered = parity.to_vec();
        for (idx, slot) in packets.iter().enumerate() {
            match slot {
                Some(pkt) if pkt.len() == self.packet_len => xor_into(&mut recovered, pkt),
                Some(_) => return Err(FecError::MismatchedLength),
                None if missing_idx.is_none() => missing_idx = Some(idx),
                None => return Err(FecError::InvalidMissingIndex),
            }
        }
        missing_idx
            .map(|idx| (idx, recovered))
            .ok_or(FecError::InvalidMissingIndex)
    }
}

fn xor_into(dst: &mut [u8], src: &[u8]) {
    for (d, s) in dst.iter_mut().zip(src.iter()) {
        *d ^= *s;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roundtrip_recovers_single_erasure() {
        let cfg = FecConfig { packet_len: 4 };
        let p0 = [0x10, 0x20, 0x30, 0x40];
        let p1 = [0xAA, 0xBB, 0xCC, 0xDD];
        let p2 = [0x01, 0x02, 0x03, 0x04];
        let parity = cfg.encode_parity(&[&p0, &p1, &p2]).unwrap();
        let (idx, rec) = cfg
            .recover_packet(&[Some(&p0), None, Some(&p2)], &parity)
            .unwrap();
        assert_eq!(idx, 1);
        assert_eq!(rec, p1);
    }

    #[test]
    fn rejects_empty_and_mismatched_inputs() {
        let cfg = FecConfig { packet_len: 4 };
        assert_eq!(cfg.encode_parity(&[]), Err(FecError::EmptyBlock));
        assert_eq!(
            cfg.encode_parity(&[&[1, 2]]),
            Err(FecError::MismatchedLength)
        );
        assert_eq!(
            cfg.recover_packet(&[None, None], &[0, 0, 0, 0]),
            Err(FecError::InvalidMissingIndex)
        );
        assert_eq!(
            cfg.recover_packet(&[None], &[0, 0]),
            Err(FecError::LengthMismatchWithParity)
        );
    }
}
