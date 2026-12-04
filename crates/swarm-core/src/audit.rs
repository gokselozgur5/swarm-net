//! Tamper-evident hash-chained audit log for swarm events.

/// Severity level for an audit event.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum AuditSeverity {
    Info,
    Warn,
    Critical,
}

/// Single immutable entry in the hash-chained audit log.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AuditEntry {
    pub seq: u64,
    pub timestamp_ms: u64,
    pub agent_id: u32,
    pub severity: AuditSeverity,
    pub event: String,
    pub prev_hash: u64,
    pub hash: u64,
}

pub(crate) fn compute_entry_hash(
    seq: u64,
    timestamp_ms: u64,
    agent_id: u32,
    severity: AuditSeverity,
    event: &str,
    prev_hash: u64,
) -> u64 {
    let mut h: u64 = 0xcbf29ce484222325;
    for b in seq.to_le_bytes() {
        h = (h ^ b as u64).wrapping_mul(0x100000001b3);
    }
    for b in timestamp_ms.to_le_bytes() {
        h = (h ^ b as u64).wrapping_mul(0x100000001b3);
    }
    for b in agent_id.to_le_bytes() {
        h = (h ^ b as u64).wrapping_mul(0x100000001b3);
    }
    h = (h ^ (severity as u8) as u64).wrapping_mul(0x100000001b3);
    for b in event.as_bytes() {
        h = (h ^ *b as u64).wrapping_mul(0x100000001b3);
    }
    for b in prev_hash.to_le_bytes() {
        h = (h ^ b as u64).wrapping_mul(0x100000001b3);
    }
    h
}
