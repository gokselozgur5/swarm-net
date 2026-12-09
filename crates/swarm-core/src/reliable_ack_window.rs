//! Sliding-window ARQ acknowledgement, timeout retransmit queue, and duplicate-seq filter.

use std::collections::{BTreeMap, HashSet};

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum AckWindowError {
    ZeroWindow,
    NonPositiveTimeout,
    WindowFull,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PendingPacket {
    pub seq: u64,
    pub payload_id: u64,
    pub sent_at_ms: i64,
    pub retries: u32,
}

#[derive(Debug, Clone)]
pub struct ReliableAckWindow {
    window_size: usize,
    timeout_ms: i64,
    next_seq: u64,
    in_flight: BTreeMap<u64, PendingPacket>,
    seen_rx: HashSet<u64>,
}

impl ReliableAckWindow {
    pub fn new(window_size: usize, timeout_ms: i64) -> Result<Self, AckWindowError> {
        if window_size == 0 {
            return Err(AckWindowError::ZeroWindow);
        }
        if timeout_ms <= 0 {
            return Err(AckWindowError::NonPositiveTimeout);
        }
        Ok(Self {
            window_size,
            timeout_ms,
            next_seq: 0,
            in_flight: BTreeMap::new(),
            seen_rx: HashSet::new(),
        })
    }

    pub fn in_flight_len(&self) -> usize {
        self.in_flight.len()
    }

    pub fn send(&mut self, payload_id: u64, now_ms: i64) -> Result<u64, AckWindowError> {
        if self.in_flight.len() >= self.window_size {
            return Err(AckWindowError::WindowFull);
        }
        let seq = self.next_seq;
        self.next_seq += 1;
        self.in_flight.insert(
            seq,
            PendingPacket {
                seq,
                payload_id,
                sent_at_ms: now_ms,
                retries: 0,
            },
        );
        Ok(seq)
    }

    pub fn ack(&mut self, seq: u64) -> bool {
        self.in_flight.remove(&seq).is_some()
    }

    pub fn collect_retransmits(&mut self, now_ms: i64) -> Vec<PendingPacket> {
        let mut due = Vec::new();
        for pkt in self.in_flight.values_mut() {
            if now_ms - pkt.sent_at_ms >= self.timeout_ms {
                pkt.sent_at_ms = now_ms;
                pkt.retries += 1;
                due.push(pkt.clone());
            }
        }
        due
    }

    pub fn accept_rx(&mut self, seq: u64) -> bool {
        self.seen_rx.insert(seq)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn guards_reject_invalid_config() {
        assert_eq!(
            ReliableAckWindow::new(0, 100).unwrap_err(),
            AckWindowError::ZeroWindow
        );
        assert_eq!(
            ReliableAckWindow::new(4, 0).unwrap_err(),
            AckWindowError::NonPositiveTimeout
        );
    }

    #[test]
    fn send_ack_and_window_full() {
        let mut win = ReliableAckWindow::new(2, 100).unwrap();
        let s0 = win.send(10, 0).unwrap();
        let s1 = win.send(11, 10).unwrap();
        assert_eq!(win.send(12, 20).unwrap_err(), AckWindowError::WindowFull);
        assert!(win.ack(s0));
        assert!(!win.ack(s0));
        assert_eq!(win.in_flight_len(), 1);
        assert!(win.ack(s1));
        assert_eq!(win.in_flight_len(), 0);
    }

    #[test]
    fn retransmit_and_duplicate_rx_filter() {
        let mut win = ReliableAckWindow::new(4, 50).unwrap();
        let s0 = win.send(99, 100).unwrap();
        assert!(win.collect_retransmits(149).is_empty());
        let due = win.collect_retransmits(150);
        assert_eq!(due.len(), 1);
        assert_eq!(due[0].seq, s0);
        assert_eq!(due[0].retries, 1);
        assert!(win.accept_rx(7));
        assert!(!win.accept_rx(7));
    }
}
