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
}
