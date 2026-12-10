//! Distributed fixed-size vector clock for swarm event ordering.

/// Causal relationship between two vector clocks.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CausalOrder {
    Equal,
    Before,
    After,
    Concurrent,
}

/// Validation errors for vector clock operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VectorClockError {
    ZeroNodes,
    NodeOutOfBounds { node_id: usize, len: usize },
    LengthMismatch { expected: usize, actual: usize },
}

/// Fixed-size vector clock tracking logical timestamps per node.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LamportVectorClock {
    clocks: Vec<u64>,
}

impl LamportVectorClock {
    /// Create a new vector clock initialized to zero for `num_nodes` nodes.
    pub fn new(num_nodes: usize) -> Result<Self, VectorClockError> {
        if num_nodes == 0 {
            return Err(VectorClockError::ZeroNodes);
        }
        Ok(Self {
            clocks: vec![0; num_nodes],
        })
    }

    pub fn len(&self) -> usize {
        self.clocks.len()
    }

    pub fn is_empty(&self) -> bool {
        self.clocks.is_empty()
    }

    pub fn as_slice(&self) -> &[u64] {
        &self.clocks
    }

    fn check_node(&self, node_id: usize) -> Result<(), VectorClockError> {
        if node_id >= self.clocks.len() {
            return Err(VectorClockError::NodeOutOfBounds {
                node_id,
                len: self.clocks.len(),
            });
        }
        Ok(())
    }

    fn check_len(&self, other: &Self) -> Result<(), VectorClockError> {
        if self.clocks.len() != other.clocks.len() {
            return Err(VectorClockError::LengthMismatch {
                expected: self.clocks.len(),
                actual: other.clocks.len(),
            });
        }
        Ok(())
    }
}
