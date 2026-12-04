//! Lightweight deterministic consensus primitives for swarm state agreement.

/// Current outcome of a consensus round.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ConsensusState {
    Pending,
    Accepted,
    Rejected,
}

/// A proposal submitted to the swarm for quorum voting.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Proposal {
    pub id: u64,
    pub topic: String,
    pub payload: Vec<u8>,
}

/// A single agent's vote on a proposal.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Vote {
    pub agent_id: u32,
    pub approve: bool,
}

/// Errors returned by consensus round operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ConsensusError {
    ZeroQuorum,
    DuplicateVote,
}
