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
