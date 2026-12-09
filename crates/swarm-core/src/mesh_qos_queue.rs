//! Strict-priority and byte-budget QoS packet scheduler for swarm mesh.

use std::collections::VecDeque;

/// Traffic priority class ordered from highest to lowest.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum QosPriority {
    Command = 0,
    Telemetry = 1,
    Bulk = 2,
}

/// Queued packet metadata and payload bytes.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct QosPacket {
    pub id: u64,
    pub priority: QosPriority,
    pub payload: Vec<u8>,
}

/// Strict-priority packet scheduler with per-class capacity guards.
#[derive(Debug, Clone)]
pub struct MeshQosQueue {
    max_per_class: usize,
    command: VecDeque<QosPacket>,
    telemetry: VecDeque<QosPacket>,
    bulk: VecDeque<QosPacket>,
}

impl MeshQosQueue {
    /// Creates a new scheduler with a per-class packet capacity limit.
    pub fn new(max_per_class: usize) -> Result<Self, &'static str> {
        if max_per_class == 0 {
            return Err("max_per_class must be greater than zero");
        }
        Ok(Self {
            max_per_class,
            command: VecDeque::new(),
            telemetry: VecDeque::new(),
            bulk: VecDeque::new(),
        })
    }

    /// Returns total queued packets across all priority classes.
    pub fn len(&self) -> usize {
        self.command.len() + self.telemetry.len() + self.bulk.len()
    }

    /// Returns true when all priority queues are empty.
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    fn queue_mut(&mut self, priority: QosPriority) -> &mut VecDeque<QosPacket> {
        match priority {
            QosPriority::Command => &mut self.command,
            QosPriority::Telemetry => &mut self.telemetry,
            QosPriority::Bulk => &mut self.bulk,
        }
    }

    /// Enqueues a packet into its priority class if capacity allows.
    pub fn enqueue(&mut self, packet: QosPacket) -> Result<(), &'static str> {
        let cap = self.max_per_class;
        let q = self.queue_mut(packet.priority);
        if q.len() >= cap {
            return Err("priority queue capacity reached");
        }
        q.push_back(packet);
        Ok(())
    }

    /// Dequeues the highest-priority packet available.
    pub fn dequeue(&mut self) -> Option<QosPacket> {
        self.command
            .pop_front()
            .or_else(|| self.telemetry.pop_front())
            .or_else(|| self.bulk.pop_front())
    }

    /// Dequeues packets in strict-priority order within the given byte budget.
    pub fn dequeue_budget(&mut self, max_bytes: usize) -> Vec<QosPacket> {
        let mut out = Vec::new();
        let mut used = 0usize;
        for q in [&mut self.command, &mut self.telemetry, &mut self.bulk] {
            while let Some(front) = q.front() {
                if used + front.payload.len() > max_bytes {
                    return out;
                }
                used += front.payload.len();
                if let Some(pkt) = q.pop_front() {
                    out.push(pkt);
                }
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pkt(id: u64, priority: QosPriority, len: usize) -> QosPacket {
        QosPacket {
            id,
            priority,
            payload: vec![0xAA; len],
        }
    }

    #[test]
    fn rejects_zero_capacity_and_enforces_limit() {
        assert!(MeshQosQueue::new(0).is_err());
        let mut q = MeshQosQueue::new(1).unwrap();
        assert!(q.enqueue(pkt(1, QosPriority::Command, 4)).is_ok());
        assert!(q.enqueue(pkt(2, QosPriority::Command, 4)).is_err());
    }

    #[test]
    fn strict_priority_dequeue_order() {
        let mut q = MeshQosQueue::new(4).unwrap();
        q.enqueue(pkt(1, QosPriority::Bulk, 8)).unwrap();
        q.enqueue(pkt(2, QosPriority::Telemetry, 8)).unwrap();
        q.enqueue(pkt(3, QosPriority::Command, 8)).unwrap();
        assert_eq!(q.dequeue().unwrap().id, 3);
        assert_eq!(q.dequeue().unwrap().id, 2);
        assert_eq!(q.dequeue().unwrap().id, 1);
        assert!(q.dequeue().is_none());
    }

    #[test]
    fn byte_budget_limits_batch() {
        let mut q = MeshQosQueue::new(4).unwrap();
        q.enqueue(pkt(1, QosPriority::Command, 10)).unwrap();
        q.enqueue(pkt(2, QosPriority::Telemetry, 10)).unwrap();
        q.enqueue(pkt(3, QosPriority::Bulk, 10)).unwrap();
        let batch = q.dequeue_budget(20);
        assert_eq!(batch.iter().map(|p| p.id).collect::<Vec<_>>(), vec![1, 2]);
        assert_eq!(q.len(), 1);
    }
}
