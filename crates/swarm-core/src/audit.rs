//! In-memory audit log. This is not the Python JSONL archive.
//!
//! `verify_chain` checks sequence order and 64-bit FNV-1a links
//! (offset basis `0xcbf29ce484222325`, prime `0x100000001b3`).
//! FNV-1a is not a cryptographic digest and does not prove that these
//! entries are a selected complete archive.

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

/// Append-only hash-chained audit log.
#[derive(Debug, Clone, Default)]
pub struct AuditLog {
    entries: Vec<AuditEntry>,
}

impl AuditLog {
    /// Creates an empty audit log.
    pub fn new() -> Self {
        Self {
            entries: Vec::new(),
        }
    }

    /// Appends a new event and links it to the previous entry hash.
    pub fn record(
        &mut self,
        timestamp_ms: u64,
        agent_id: u32,
        severity: AuditSeverity,
        event: impl Into<String>,
    ) -> &AuditEntry {
        let seq = self.entries.len() as u64;
        let prev_hash = self.entries.last().map_or(0, |e| e.hash);
        let event = event.into();
        let hash = compute_entry_hash(seq, timestamp_ms, agent_id, severity, &event, prev_hash);
        self.entries.push(AuditEntry {
            seq,
            timestamp_ms,
            agent_id,
            severity,
            event,
            prev_hash,
            hash,
        });
        self.entries.last().expect("just pushed")
    }

    /// Checks sequence order and FNV-1a links of the entries held now.
    ///
    /// A shorter consistent log still passes. This is not complete-archive verification.
    pub fn verify_chain(&self) -> bool {
        let mut expected_prev = 0u64;
        for (idx, e) in self.entries.iter().enumerate() {
            if e.seq != idx as u64 || e.prev_hash != expected_prev {
                return false;
            }
            let expected = compute_entry_hash(
                e.seq,
                e.timestamp_ms,
                e.agent_id,
                e.severity,
                &e.event,
                e.prev_hash,
            );
            if e.hash != expected {
                return false;
            }
            expected_prev = e.hash;
        }
        true
    }

    /// Borrows entries matching at least the given severity, in insertion order.
    pub fn iter_at_least(
        &self,
        min_severity: AuditSeverity,
    ) -> impl Iterator<Item = &AuditEntry> + '_ {
        self.entries
            .iter()
            .filter(move |e| e.severity >= min_severity)
    }

    /// Returns all entries matching at least the given severity.
    pub fn entries_at_least(&self, min_severity: AuditSeverity) -> Vec<&AuditEntry> {
        self.iter_at_least(min_severity).collect()
    }

    /// Returns how many entries match at least the given severity.
    pub fn count_at_least(&self, min_severity: AuditSeverity) -> usize {
        self.iter_at_least(min_severity).count()
    }

    /// Returns the number of recorded entries.
    pub fn len(&self) -> usize {
        self.entries.len()
    }

    /// Returns true if no entries have been recorded.
    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::{Mutex, MutexGuard, OnceLock};

    fn audit_serial() -> MutexGuard<'static, ()> {
        static LOCK: OnceLock<Mutex<()>> = OnceLock::new();
        LOCK.get_or_init(|| Mutex::new(()))
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
    }

    #[test]
    fn sha256_boot_tag_matches_known_vector() {
        let _guard = audit_serial();
        let mut log = AuditLog::new();
        let entry = log.record(100, 1, AuditSeverity::Info, "boot");
        assert_eq!(entry.hash, 0x9e25_3090_3ce4_eb50);
    }

    #[test]
    fn record_and_verify_chain() {
        let _guard = audit_serial();
        let mut log = AuditLog::new();
        assert!(log.is_empty());
        log.record(100, 1, AuditSeverity::Info, "boot");
        log.record(200, 2, AuditSeverity::Warn, "low_battery");
        log.record(300, 1, AuditSeverity::Critical, "geofence_breach");
        assert_eq!(log.len(), 3);
        assert!(log.verify_chain());
    }

    #[test]
    fn tamper_detection_fails_verification() {
        let _guard = audit_serial();
        let mut log = AuditLog::new();
        log.record(100, 1, AuditSeverity::Info, "boot");
        log.record(200, 2, AuditSeverity::Warn, "drift");
        log.entries[0].event = "tampered".to_string();
        assert!(!log.verify_chain());
    }

    #[test]
    fn severity_filtering() {
        let _guard = audit_serial();
        let mut log = AuditLog::new();
        log.record(10, 1, AuditSeverity::Info, "init");
        log.record(20, 1, AuditSeverity::Warn, "wind");
        log.record(30, 2, AuditSeverity::Critical, "link_loss");
        assert_eq!(log.count_at_least(AuditSeverity::Warn), 2);
        assert_eq!(log.count_at_least(AuditSeverity::Critical), 1);
    }

    #[test]
    fn severity_iter_empty_and_no_match_yield_nothing() {
        let _guard = audit_serial();
        let log = AuditLog::new();
        assert_eq!(log.iter_at_least(AuditSeverity::Info).count(), 0);
        let mut log = AuditLog::new();
        log.record(1, 1, AuditSeverity::Info, "a");
        assert_eq!(log.iter_at_least(AuditSeverity::Critical).count(), 0);
    }

    #[test]
    fn severity_iter_matches_eager_insertion_order() {
        let _guard = audit_serial();
        let log = log_with_alternating_severities(9);
        let eager = log.entries_at_least(AuditSeverity::Warn);
        let lazy: Vec<_> = log.iter_at_least(AuditSeverity::Warn).collect();
        assert_eq!(eager, lazy);
    }

    fn log_with_alternating_severities(n: usize) -> AuditLog {
        let mut log = AuditLog::new();
        for i in 0..n {
            let severity = match i % 3 {
                0 => AuditSeverity::Info,
                1 => AuditSeverity::Warn,
                _ => AuditSeverity::Critical,
            };
            log.record(i as u64, 1, severity, "evt");
        }
        log
    }

    fn with_alloc_probe<F: FnOnce() -> T, T>(f: F) -> T {
        use crate::test_alloc;
        test_alloc::reset();
        let out = f();
        assert_eq!(test_alloc::requests(), 0);
        out
    }

    fn log_all_info(n: usize) -> AuditLog {
        let mut log = AuditLog::new();
        for i in 0..n {
            log.record(i as u64, 1, AuditSeverity::Info, "evt");
        }
        log
    }

    #[test]
    fn severity_first_match_avoids_result_vector_allocation() {
        let _guard = audit_serial();
        let log = log_all_info(8192);
        let first = with_alloc_probe(|| log.iter_at_least(AuditSeverity::Info).next());
        assert_eq!(first, Some(&log.entries[0]));
    }

    #[test]
    fn severity_count_avoids_result_vector_allocation() {
        let _guard = audit_serial();
        let log = log_all_info(8192);
        let count = with_alloc_probe(|| log.count_at_least(AuditSeverity::Info));
        assert_eq!(count, 8192);
    }
}
