//! P2P mesh wire frame and beacon adapter for ghostmesh.

/// 4-byte protocol magic header (`GM01`).
pub const MAGIC: [u8; 4] = *b"GM01";

/// Current ghostmesh wire protocol version.
pub const PROTOCOL_VERSION: u8 = 1;

/// Wire frame payload kind.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum FrameKind {
    Beacon = 1,
    Heartbeat = 2,
    Payload = 3,
}

impl FrameKind {
    pub(crate) fn from_u8(val: u8) -> Result<Self, FrameError> {
        match val {
            1 => Ok(Self::Beacon),
            2 => Ok(Self::Heartbeat),
            3 => Ok(Self::Payload),
            other => Err(FrameError::UnknownKind(other)),
        }
    }
}

/// Errors returned while encoding or decoding a ghostmesh wire frame.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum FrameError {
    Truncated,
    PayloadTooLarge,
    TrailingBytes,
    InvalidMagic,
    UnsupportedVersion(u8),
    UnknownKind(u8),
}

/// Fixed-header P2P mesh wire frame.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct WireFrame {
    pub kind: FrameKind,
    pub sender_id: u32,
    pub seq: u32,
    pub payload: Vec<u8>,
}

impl WireFrame {
    const HEADER_LEN: usize = 16;

    /// Encode the wire frame into a big-endian byte vector.
    pub fn encode(&self) -> Result<Vec<u8>, FrameError> {
        let len = u16::try_from(self.payload.len())
            .map_err(|_| FrameError::PayloadTooLarge)?
            .to_be_bytes();
        let mut buf = Vec::with_capacity(Self::HEADER_LEN + self.payload.len());
        buf.extend_from_slice(&MAGIC);
        buf.push(PROTOCOL_VERSION);
        buf.push(self.kind as u8);
        buf.extend_from_slice(&self.sender_id.to_be_bytes());
        buf.extend_from_slice(&self.seq.to_be_bytes());
        buf.extend_from_slice(&len);
        buf.extend_from_slice(&self.payload);
        Ok(buf)
    }

    /// Decode a wire frame from raw bytes.
    pub fn decode(bytes: &[u8]) -> Result<Self, FrameError> {
        if bytes.len() < Self::HEADER_LEN {
            return Err(FrameError::Truncated);
        }
        if bytes[0..4] != MAGIC {
            return Err(FrameError::InvalidMagic);
        }
        if bytes[4] != PROTOCOL_VERSION {
            return Err(FrameError::UnsupportedVersion(bytes[4]));
        }
        let kind = FrameKind::from_u8(bytes[5])?;
        let sender_id = u32::from_be_bytes(bytes[6..10].try_into().unwrap());
        let seq = u32::from_be_bytes(bytes[10..14].try_into().unwrap());
        let payload_len = u16::from_be_bytes(bytes[14..16].try_into().unwrap()) as usize;
        if bytes.len() < Self::HEADER_LEN + payload_len {
            return Err(FrameError::Truncated);
        }
        if bytes.len() > Self::HEADER_LEN + payload_len {
            return Err(FrameError::TrailingBytes);
        }
        Ok(Self {
            kind,
            sender_id,
            seq,
            payload: bytes[16..16 + payload_len].to_vec(),
        })
    }
}

use std::collections::BTreeMap;

/// Active peer record tracked by the beacon adapter.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PeerEntry {
    pub peer_id: u32,
    pub last_seq: u32,
    pub last_seen_ms: u64,
}

/// Beacon adapter for ghostmesh peer discovery and liveness.
#[derive(Debug, Default)]
pub struct BeaconAdapter {
    ttl_ms: u64,
    peers: BTreeMap<u32, PeerEntry>,
}

impl BeaconAdapter {
    /// Create a beacon adapter with the given peer expiry TTL in milliseconds.
    pub fn new(ttl_ms: u64) -> Self {
        Self {
            ttl_ms,
            peers: BTreeMap::new(),
        }
    }

    /// Build a beacon wire frame for `local_id` at `seq`.
    pub fn build_beacon(local_id: u32, seq: u32) -> WireFrame {
        WireFrame {
            kind: FrameKind::Beacon,
            sender_id: local_id,
            seq,
            payload: Vec::new(),
        }
    }

    /// Ingest an inbound beacon or heartbeat frame and update peer liveness.
    pub fn ingest_frame(&mut self, frame: &WireFrame, now_ms: u64) {
        if !matches!(frame.kind, FrameKind::Beacon | FrameKind::Heartbeat) {
            return;
        }
        if let Some(existing) = self.peers.get_mut(&frame.sender_id) {
            if (frame.seq.wrapping_sub(existing.last_seq) as i32) > 0 {
                existing.last_seq = frame.seq;
                existing.last_seen_ms = now_ms;
            }
            return;
        }
        self.peers.insert(
            frame.sender_id,
            PeerEntry {
                peer_id: frame.sender_id,
                last_seq: frame.seq,
                last_seen_ms: now_ms,
            },
        );
    }

    /// Remove peers whose last seen timestamp exceeds `ttl_ms` and return active count.
    pub fn prune_expired(&mut self, now_ms: u64) -> usize {
        self.peers
            .retain(|_, p| now_ms.saturating_sub(p.last_seen_ms) <= self.ttl_ms);
        self.peers.len()
    }

    /// Return the number of currently tracked peers.
    pub fn peer_count(&self) -> usize {
        self.peers.len()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn payload_length_boundary_cannot_silently_truncate() {
        let mut frame = WireFrame {
            kind: FrameKind::Payload,
            sender_id: 7,
            seq: 1,
            payload: vec![42; u16::MAX as usize],
        };
        let encoded = frame.encode().unwrap();
        assert_eq!(WireFrame::decode(&encoded), Ok(frame.clone()));
        frame.payload.push(42);
        assert_eq!(frame.encode(), Err(FrameError::PayloadTooLarge));
    }

    #[test]
    fn rejects_trailing_bytes_after_a_frame() {
        let mut bytes = BeaconAdapter::build_beacon(1, 1).encode().unwrap();
        bytes.push(0);
        assert_eq!(WireFrame::decode(&bytes), Err(FrameError::TrailingBytes));
    }

    #[test]
    fn wire_frame_round_trip() {
        let frame = WireFrame {
            kind: FrameKind::Payload,
            sender_id: 42,
            seq: 7,
            payload: b"ping".to_vec(),
        };
        let encoded = frame.encode().unwrap();
        let decoded = WireFrame::decode(&encoded).expect("valid frame");
        assert_eq!(decoded, frame);
    }

    #[test]
    fn wire_frame_rejects_bad_magic_and_short_buf() {
        assert_eq!(WireFrame::decode(&[0u8; 4]), Err(FrameError::Truncated));
        let mut bad = BeaconAdapter::build_beacon(1, 1).encode().unwrap();
        bad[0] = b'X';
        assert_eq!(WireFrame::decode(&bad), Err(FrameError::InvalidMagic));
    }

    #[test]
    fn beacon_adapter_tracks_and_prunes_peers() {
        let mut adapter = BeaconAdapter::new(1_000);
        let b1 = BeaconAdapter::build_beacon(10, 1);
        let b2 = BeaconAdapter::build_beacon(20, 2);
        adapter.ingest_frame(&b1, 100);
        adapter.ingest_frame(&b2, 800);
        assert_eq!(adapter.peer_count(), 2);
        assert_eq!(adapter.prune_expired(1_200), 1);
        assert_eq!(adapter.peer_count(), 1);
    }

    #[test]
    fn decodes_python_ghostmesh_beacon_fixture() {
        // Shared fixture from Python GhostMeshAdapter.encode_drone_state(DroneState("d7", Vec3(1, 2, 3))).
        let hex = "474d30310101f8f519530000000100527b226e6f64655f6964223a226437222c22706f73223a5b312c322c335d2c2262617474657279223a3130302e302c22616c697665223a747275652c22736571223a312c226e65696768626f7273223a5b5d7d";
        let bytes: Vec<u8> = (0..hex.len())
            .step_by(2)
            .map(|i| u8::from_str_radix(&hex[i..i + 2], 16).unwrap())
            .collect();
        let frame = WireFrame::decode(&bytes).expect("python GM01 beacon should decode");
        assert_eq!(frame.kind, FrameKind::Beacon);
        assert_eq!(frame.sender_id, 4_176_812_371);
        assert_eq!(frame.seq, 1);
        assert_eq!(frame.payload.len(), 82);

        let mut adapter = BeaconAdapter::new(1_000);
        adapter.ingest_frame(&frame, 500);
        assert_eq!(adapter.peer_count(), 1);
    }

    #[test]
    fn late_duplicate_and_replayed_frames_do_not_refresh_liveness() {
        let mut adapter = BeaconAdapter::new(1_000);
        adapter.ingest_frame(&BeaconAdapter::build_beacon(7, 50), 0);
        adapter.ingest_frame(&BeaconAdapter::build_beacon(7, 10), 900);
        assert_eq!(adapter.prune_expired(1_500), 0);

        let mut dup = BeaconAdapter::new(1_000);
        dup.ingest_frame(&BeaconAdapter::build_beacon(7, 50), 0);
        dup.ingest_frame(&BeaconAdapter::build_beacon(7, 50), 900);
        assert_eq!(dup.prune_expired(1_500), 0);

        let mut hb = BeaconAdapter::new(1_000);
        hb.ingest_frame(&BeaconAdapter::build_beacon(7, 50), 0);
        let old_hb = WireFrame {
            kind: FrameKind::Heartbeat,
            sender_id: 7,
            seq: 10,
            payload: Vec::new(),
        };
        hb.ingest_frame(&old_hb, 900);
        assert_eq!(hb.prune_expired(1_500), 0);

        let mut wrap = BeaconAdapter::new(1_000);
        wrap.ingest_frame(&BeaconAdapter::build_beacon(7, u32::MAX), 0);
        wrap.ingest_frame(&BeaconAdapter::build_beacon(7, 0), 900);
        assert_eq!(wrap.prune_expired(1_500), 1);
    }
}
