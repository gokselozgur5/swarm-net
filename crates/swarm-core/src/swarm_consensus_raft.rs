//! Lightweight swarm leader election and term lease with split-brain guard.

use std::collections::{BTreeMap, BTreeSet};

/// Fractional clock-drift safety margin subtracted from leader lease duration.
const LEADER_LEASE_DRIFT_FACTOR: f64 = 0.05;

/// Errors returned by Raft election and lease operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RaftError {
    InvalidConfig,
    InvalidInput,
    NotLeader,
    StaleTerm,
    TermExhausted,
}

/// Consensus role of a node within the current Raft term.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RaftRole {
    Follower,
    Candidate,
    Leader,
}

/// Timing and quorum configuration for swarm Raft consensus.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RaftConfig {
    pub cluster_size: usize,
    pub election_timeout_s: f64,
    pub heartbeat_interval_s: f64,
    pub lease_duration_s: f64,
}

impl Default for RaftConfig {
    fn default() -> Self {
        Self {
            cluster_size: 3,
            election_timeout_s: 1.5,
            heartbeat_interval_s: 0.3,
            lease_duration_s: 1.2,
        }
    }
}

impl RaftConfig {
    /// Validates cluster size, finite positive timings, and lease ordering.
    pub fn validate(&self) -> Result<(), RaftError> {
        let valid_times = [
            self.election_timeout_s,
            self.heartbeat_interval_s,
            self.lease_duration_s,
        ]
        .iter()
        .all(|v| v.is_finite() && *v > 0.0);
        if self.cluster_size == 0
            || !valid_times
            || self.heartbeat_interval_s >= self.lease_duration_s
            || self.lease_duration_s > self.election_timeout_s
        {
            return Err(RaftError::InvalidConfig);
        }
        Ok(())
    }

    /// Returns the strict majority quorum required for leader election and lease renewal.
    pub fn quorum_size(&self) -> usize {
        self.cluster_size / 2 + 1
    }
}

/// Computes the strict majority quorum size for a cluster of `cluster_size` nodes.
pub fn quorum_threshold(cluster_size: usize) -> Result<usize, RaftError> {
    if cluster_size == 0 {
        return Err(RaftError::InvalidConfig);
    }
    Ok(cluster_size / 2 + 1)
}

/// Checks whether a candidate log is at least as up-to-date as the local log.
pub fn is_log_up_to_date(cand_term: u64, cand_idx: u64, local_term: u64, local_idx: u64) -> bool {
    cand_term > local_term || (cand_term == local_term && cand_idx >= local_idx)
}

/// Candidate vote request for a Raft election term.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VoteRequest {
    pub term: u64,
    pub candidate_id: u32,
    pub last_log_index: u64,
    pub last_log_term: u64,
}

/// Voter response to a candidate's vote request.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VoteReply {
    pub term: u64,
    pub voter_id: u32,
    pub vote_granted: bool,
}

/// Leader heartbeat and lease-renewal frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Heartbeat {
    pub term: u64,
    pub leader_id: u32,
    pub timestamp_s: f64,
    pub commit_index: u64,
}

/// Follower acknowledgment of a leader heartbeat frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HeartbeatAck {
    /// Whether the receiver accepted this heartbeat.
    pub accepted: bool,
    pub term: u64,
    pub follower_id: u32,
    pub ack_time_s: f64,
}

/// Evaluated leader-lease validity at a query timestamp.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LeaseStatus {
    pub is_valid: bool,
    pub remaining_s: f64,
    pub leader_id: Option<u32>,
    pub term: u64,
}

fn validate_time(now_s: f64) -> Result<(), RaftError> {
    if !now_s.is_finite() || now_s < 0.0 {
        return Err(RaftError::InvalidInput);
    }
    Ok(())
}

/// Evaluates whether a leader lease deadline remains valid at `now_s`.
pub fn evaluate_lease_guard(
    lease_deadline_s: Option<f64>,
    now_s: f64,
    term: u64,
    leader_id: Option<u32>,
) -> Result<LeaseStatus, RaftError> {
    validate_time(now_s)?;
    let remaining_s = lease_deadline_s.map_or(0.0, |dl| (dl - now_s).max(0.0));
    let is_valid = leader_id.is_some() && remaining_s > 0.0;
    Ok(LeaseStatus {
        is_valid,
        remaining_s,
        leader_id,
        term,
    })
}

/// Point-in-time consensus snapshot of a Raft node.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NodeSnapshot {
    pub node_id: u32,
    pub role: RaftRole,
    pub current_term: u64,
    pub voted_for: Option<u32>,
    pub leader_id: Option<u32>,
    pub lease_valid: bool,
    pub votes_received: usize,
}

/// Stateful Raft leader election and lease-guarded node state machine.
#[derive(Debug, Clone)]
pub struct RaftNode {
    pub node_id: u32,
    pub config: RaftConfig,
    role: RaftRole,
    current_term: u64,
    voted_for: Option<u32>,
    leader_id: Option<u32>,
    last_log_term: u64,
    last_log_index: u64,
    election_deadline_s: f64,
    lease_deadline_s: Option<f64>,
    votes_granted: BTreeSet<u32>,
    lease_acks: BTreeMap<u32, f64>,
}

impl RaftNode {
    /// Initializes a node as a Follower with validated timing configuration.
    pub fn new(node_id: u32, config: RaftConfig, now_s: f64) -> Result<Self, RaftError> {
        config.validate()?;
        validate_time(now_s)?;
        Ok(Self {
            node_id,
            config,
            role: RaftRole::Follower,
            current_term: 0,
            voted_for: None,
            leader_id: None,
            last_log_term: 0,
            last_log_index: 0,
            election_deadline_s: now_s + config.election_timeout_s,
            lease_deadline_s: None,
            votes_granted: BTreeSet::new(),
            lease_acks: BTreeMap::new(),
        })
    }

    /// Updates the local log head metadata used during vote freshness checks.
    pub fn set_log_head(&mut self, log_term: u64, log_index: u64) {
        self.last_log_term = log_term;
        self.last_log_index = log_index;
    }

    /// Evaluates the current leader lease status at `now_s`.
    pub fn lease_status(&self, now_s: f64) -> Result<LeaseStatus, RaftError> {
        evaluate_lease_guard(
            self.lease_deadline_s,
            now_s,
            self.current_term,
            self.leader_id,
        )
    }

    /// Returns a point-in-time snapshot of node consensus state at `now_s`.
    pub fn snapshot(&self, now_s: f64) -> Result<NodeSnapshot, RaftError> {
        let lease = self.lease_status(now_s)?;
        Ok(NodeSnapshot {
            node_id: self.node_id,
            role: self.role,
            current_term: self.current_term,
            voted_for: self.voted_for,
            leader_id: self.leader_id,
            lease_valid: lease.is_valid,
            votes_received: self.votes_granted.len(),
        })
    }
}

impl RaftNode {
    fn step_down(&mut self, new_term: u64, now_s: f64) {
        if new_term > self.current_term {
            self.voted_for = None;
        }
        self.current_term = new_term;
        self.role = RaftRole::Follower;
        self.leader_id = None;
        self.votes_granted.clear();
        self.lease_acks.clear();
        self.lease_deadline_s = None;
        self.election_deadline_s = now_s + self.config.election_timeout_s;
    }

    fn promote_to_leader(&mut self, now_s: f64) {
        self.role = RaftRole::Leader;
        self.leader_id = Some(self.node_id);
        self.lease_acks.clear();
        self.lease_acks.insert(self.node_id, now_s);
        let deadline = now_s + self.config.lease_duration_s;
        self.election_deadline_s = deadline;
        self.lease_deadline_s = (self.config.quorum_size() == 1).then_some(deadline);
    }

    /// Transitions node to Candidate for the next term and returns a `VoteRequest`.
    pub fn start_election(&mut self, now_s: f64) -> Result<VoteRequest, RaftError> {
        validate_time(now_s)?;
        self.current_term = self
            .current_term
            .checked_add(1)
            .ok_or(RaftError::TermExhausted)?;
        self.role = RaftRole::Candidate;
        self.voted_for = Some(self.node_id);
        self.leader_id = None;
        self.lease_deadline_s = None;
        self.lease_acks.clear();
        self.votes_granted.clear();
        self.votes_granted.insert(self.node_id);
        self.election_deadline_s = now_s + self.config.election_timeout_s;
        if self.votes_granted.len() >= self.config.quorum_size() {
            self.promote_to_leader(now_s);
        }
        Ok(VoteRequest {
            term: self.current_term,
            candidate_id: self.node_id,
            last_log_index: self.last_log_index,
            last_log_term: self.last_log_term,
        })
    }
}

impl RaftNode {
    /// Evaluates an incoming `VoteRequest` with split-brain lease guard and log freshness check.
    pub fn handle_vote_request(
        &mut self,
        req: VoteRequest,
        now_s: f64,
    ) -> Result<VoteReply, RaftError> {
        validate_time(now_s)?;
        if self.lease_status(now_s)?.is_valid && self.leader_id != Some(req.candidate_id) {
            return Ok(VoteReply {
                term: self.current_term,
                voter_id: self.node_id,
                vote_granted: false,
            });
        }
        if req.term < self.current_term {
            return Ok(VoteReply {
                term: self.current_term,
                voter_id: self.node_id,
                vote_granted: false,
            });
        }
        if req.term > self.current_term {
            self.step_down(req.term, now_s);
        }
        let can_vote = self.voted_for.is_none() || self.voted_for == Some(req.candidate_id);
        let log_ok = is_log_up_to_date(
            req.last_log_term,
            req.last_log_index,
            self.last_log_term,
            self.last_log_index,
        );
        let vote_granted = can_vote && log_ok;
        if vote_granted {
            self.voted_for = Some(req.candidate_id);
            self.election_deadline_s = now_s + self.config.election_timeout_s;
        }
        Ok(VoteReply {
            term: self.current_term,
            voter_id: self.node_id,
            vote_granted,
        })
    }

    /// Processes a `VoteReply` and promotes the Candidate to Leader once quorum is met.
    pub fn receive_vote_reply(
        &mut self,
        reply: VoteReply,
        now_s: f64,
    ) -> Result<RaftRole, RaftError> {
        validate_time(now_s)?;
        if reply.term > self.current_term {
            self.step_down(reply.term, now_s);
            return Ok(self.role);
        }
        if self.role == RaftRole::Candidate && reply.term == self.current_term && reply.vote_granted
        {
            self.votes_granted.insert(reply.voter_id);
            if self.votes_granted.len() >= self.config.quorum_size() {
                self.promote_to_leader(now_s);
            }
        }
        Ok(self.role)
    }
}

impl RaftNode {
    /// Emits a leader heartbeat frame and records the leader's local lease ack.
    pub fn emit_heartbeat(
        &mut self,
        now_s: f64,
        commit_index: u64,
    ) -> Result<Heartbeat, RaftError> {
        validate_time(now_s)?;
        if self.role != RaftRole::Leader {
            return Err(RaftError::NotLeader);
        }
        self.lease_acks.insert(self.node_id, now_s);
        if self.config.quorum_size() == 1 {
            self.lease_deadline_s = Some(now_s + self.config.lease_duration_s);
        }
        Ok(Heartbeat {
            term: self.current_term,
            leader_id: self.node_id,
            timestamp_s: now_s,
            commit_index,
        })
    }

    /// Processes a leader heartbeat on a Follower or Candidate and renews its lease view.
    pub fn receive_heartbeat(
        &mut self,
        hb: Heartbeat,
        now_s: f64,
    ) -> Result<HeartbeatAck, RaftError> {
        validate_time(now_s)?;
        validate_time(hb.timestamp_s)?;
        if hb.term < self.current_term {
            return Err(RaftError::StaleTerm);
        }
        if hb.term > self.current_term {
            self.step_down(hb.term, now_s);
            return Ok(HeartbeatAck {
                accepted: false,
                term: self.current_term,
                follower_id: self.node_id,
                ack_time_s: hb.timestamp_s,
            });
        }
        if self.role == RaftRole::Leader
            || (self.leader_id.is_some() && self.leader_id != Some(hb.leader_id))
        {
            return Ok(HeartbeatAck {
                accepted: false,
                term: self.current_term,
                follower_id: self.node_id,
                ack_time_s: hb.timestamp_s,
            });
        }
        if self.role == RaftRole::Candidate {
            self.role = RaftRole::Follower;
            self.votes_granted.clear();
        }
        self.leader_id = Some(hb.leader_id);
        self.election_deadline_s = now_s + self.config.election_timeout_s;
        self.lease_deadline_s = Some(now_s + self.config.lease_duration_s);
        Ok(HeartbeatAck {
            accepted: true,
            term: self.current_term,
            follower_id: self.node_id,
            ack_time_s: hb.timestamp_s,
        })
    }
}

impl RaftNode {
    /// Records a follower heartbeat ack and extends the leader lease across a quorum.
    pub fn record_heartbeat_ack(
        &mut self,
        ack: HeartbeatAck,
        now_s: f64,
    ) -> Result<LeaseStatus, RaftError> {
        validate_time(now_s)?;
        validate_time(ack.ack_time_s)?;
        if ack.term > self.current_term {
            self.step_down(ack.term, now_s);
            return self.lease_status(now_s);
        }
        if self.role != RaftRole::Leader {
            return Err(RaftError::NotLeader);
        }
        if ack.term < self.current_term {
            return Err(RaftError::StaleTerm);
        }
        if !ack.accepted {
            return self.lease_status(now_s);
        }
        let echoed_send_s = ack.ack_time_s.min(now_s);
        self.lease_acks
            .entry(ack.follower_id)
            .and_modify(|t| *t = t.max(echoed_send_s))
            .or_insert(echoed_send_s);
        let quorum = self.config.quorum_size();
        if self.lease_acks.len() >= quorum {
            let mut times: Vec<f64> = self.lease_acks.values().copied().collect();
            times.sort_by(|a, b| b.total_cmp(a));
            let effective_lease_s =
                self.config.lease_duration_s * (1.0 - LEADER_LEASE_DRIFT_FACTOR);
            self.lease_deadline_s = Some(times[quorum - 1] + effective_lease_s);
        }
        self.lease_status(now_s)
    }

    /// Steps down a Leader whose quorum lease has expired at `now_s`.
    pub fn tick(&mut self, now_s: f64) -> Result<RaftRole, RaftError> {
        validate_time(now_s)?;
        // Until the first quorum responds, promotion starts only a grace period.
        let deadline = self.lease_deadline_s.unwrap_or(self.election_deadline_s);
        if self.role == RaftRole::Leader && now_s >= deadline {
            self.step_down(self.current_term, now_s);
        }
        Ok(self.role)
    }

    /// Returns true if a Follower or Candidate has passed its election timeout at `now_s`.
    pub fn is_election_timed_out(&self, now_s: f64) -> Result<bool, RaftError> {
        validate_time(now_s)?;
        Ok(self.role != RaftRole::Leader && now_s >= self.election_deadline_s)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn config_validation_and_quorum_math() {
        let cfg = RaftConfig::default();
        assert!(cfg.validate().is_ok());
        assert_eq!(cfg.quorum_size(), 2);
        assert_eq!(quorum_threshold(1).unwrap(), 1);
        assert_eq!(quorum_threshold(5).unwrap(), 3);
        assert_eq!(quorum_threshold(0).unwrap_err(), RaftError::InvalidConfig);
        let bad = RaftConfig {
            heartbeat_interval_s: 1.3,
            ..cfg
        };
        assert_eq!(bad.validate().unwrap_err(), RaftError::InvalidConfig);
        assert!(is_log_up_to_date(2, 1, 1, 99));
        assert!(!is_log_up_to_date(2, 3, 2, 4));
    }

    #[test]
    fn single_node_promotes_immediately_with_valid_lease() {
        let cfg = RaftConfig {
            cluster_size: 1,
            ..RaftConfig::default()
        };
        let mut node = RaftNode::new(1, cfg, 0.0).unwrap();
        let req = node.start_election(0.5).unwrap();
        assert_eq!(req.term, 1);
        let snap = node.snapshot(0.6).unwrap();
        assert_eq!(snap.role, RaftRole::Leader);
        assert_eq!(snap.leader_id, Some(1));
        assert!(snap.lease_valid);
    }

    #[test]
    fn exhausted_term_leaves_election_state_unchanged() {
        let mut node = RaftNode::new(1, RaftConfig::default(), 0.0).unwrap();
        node.current_term = u64::MAX - 1;
        assert_eq!(node.start_election(1.0).unwrap().term, u64::MAX);
        let before = node.snapshot(2.0).unwrap();
        assert_eq!(node.start_election(2.0), Err(RaftError::TermExhausted));
        assert_eq!(node.snapshot(2.0).unwrap(), before);
    }

    #[test]
    fn three_node_quorum_election_deduplicates_votes() {
        let cfg = RaftConfig::default();
        let mut n1 = RaftNode::new(1, cfg, 0.0).unwrap();
        let mut n2 = RaftNode::new(2, cfg, 0.0).unwrap();
        let req = n1.start_election(1.6).unwrap();
        let reply = n2.handle_vote_request(req, 1.65).unwrap();
        assert!(reply.vote_granted);
        assert_eq!(n1.receive_vote_reply(reply, 1.7).unwrap(), RaftRole::Leader);
        let dup = VoteReply {
            term: 1,
            voter_id: 2,
            vote_granted: true,
        };
        assert_eq!(n1.receive_vote_reply(dup, 1.75).unwrap(), RaftRole::Leader);
        assert_eq!(n1.snapshot(1.8).unwrap().votes_received, 2);
    }

    #[test]
    fn lease_expiry_preserves_vote_until_next_term() {
        let cfg = RaftConfig::default();
        let mut leader = RaftNode::new(1, cfg, 0.0).unwrap();
        let mut voter = RaftNode::new(2, cfg, 0.0).unwrap();
        let mut rival = RaftNode::new(3, cfg, 0.0).unwrap();
        let request = leader.start_election(1.6).unwrap();
        let delayed = rival.start_election(1.6).unwrap();
        let vote = voter.handle_vote_request(request, 1.65).unwrap();
        assert_eq!(
            leader.receive_vote_reply(vote, 1.7).unwrap(),
            RaftRole::Leader
        );
        assert_eq!(leader.tick(2.9).unwrap(), RaftRole::Follower);
        assert!(
            !leader
                .handle_vote_request(delayed, 2.95)
                .unwrap()
                .vote_granted
        );
        let next = rival.start_election(3.0).unwrap();
        assert!(leader.handle_vote_request(next, 3.1).unwrap().vote_granted);
    }

    #[test]
    fn stale_log_is_rejected_and_higher_term_steps_down() {
        let cfg = RaftConfig::default();
        let mut voter = RaftNode::new(2, cfg, 0.0).unwrap();
        voter.set_log_head(3, 10);
        let stale_req = VoteRequest {
            term: 4,
            candidate_id: 1,
            last_log_index: 20,
            last_log_term: 2,
        };
        let rep = voter.handle_vote_request(stale_req, 1.0).unwrap();
        assert!(!rep.vote_granted);
        assert_eq!(rep.term, 4);
        let mut cand = RaftNode::new(1, cfg, 0.0).unwrap();
        cand.start_election(1.0).unwrap();
        let higher = VoteReply {
            term: 5,
            voter_id: 3,
            vote_granted: false,
        };
        assert_eq!(
            cand.receive_vote_reply(higher, 1.1).unwrap(),
            RaftRole::Follower
        );
        assert_eq!(cand.snapshot(1.1).unwrap().current_term, 5);
    }

    #[test]
    fn leader_keeps_identity_on_equal_term_peer_heartbeat() {
        let cfg = RaftConfig {
            cluster_size: 1,
            ..RaftConfig::default()
        };
        let mut leader = RaftNode::new(1, cfg, 0.0).unwrap();
        leader.start_election(0.5).unwrap();
        assert_eq!(leader.snapshot(0.6).unwrap().role, RaftRole::Leader);
        let rogue = Heartbeat {
            term: 1,
            leader_id: 2,
            timestamp_s: 0.7,
            commit_index: 99,
        };
        leader.receive_heartbeat(rogue, 0.75).unwrap();
        let snap = leader.snapshot(0.75).unwrap();
        assert_eq!(snap.role, RaftRole::Leader);
        assert_eq!(snap.leader_id, Some(1));
    }

    #[test]
    fn rejected_heartbeat_does_not_extend_the_leader_lease() {
        let cfg = RaftConfig::default();
        let mut leader = RaftNode::new(1, cfg, 0.0).unwrap();
        let mut voter = RaftNode::new(2, cfg, 0.0).unwrap();
        let mut late = RaftNode::new(3, cfg, 0.0).unwrap();
        let req = leader.start_election(1.6).unwrap();
        let vote = voter.handle_vote_request(req, 1.61).unwrap();
        leader.receive_vote_reply(vote, 1.62).unwrap();
        let hb = leader.emit_heartbeat(2.5, 0).unwrap();
        let ack = late.receive_heartbeat(hb, 2.51).unwrap();
        assert!(!late.lease_status(2.51).unwrap().is_valid);
        leader.record_heartbeat_ack(ack, 2.52).unwrap();
        assert_eq!(leader.tick(2.9).unwrap(), RaftRole::Follower);
    }

    #[test]
    fn promotion_and_loopback_do_not_establish_a_quorum_lease() {
        let cfg = RaftConfig::default();
        let mut leader = RaftNode::new(1, cfg, 0.0).unwrap();
        let mut voter = RaftNode::new(2, cfg, 0.0).unwrap();
        let req = leader.start_election(1.5).unwrap();
        let vote = voter.handle_vote_request(req, 1.55).unwrap();
        leader.receive_vote_reply(vote, 1.6).unwrap();
        assert!(!leader.lease_status(1.6).unwrap().is_valid);
        assert_eq!(leader.tick(1.65).unwrap(), RaftRole::Leader);

        let hb = leader.emit_heartbeat(2.5, 0).unwrap();
        let loopback = leader.receive_heartbeat(hb, 2.51).unwrap();
        assert!(!loopback.accepted);
        assert!(
            !leader
                .record_heartbeat_ack(loopback, 2.52)
                .unwrap()
                .is_valid
        );
        assert_eq!(leader.tick(2.9).unwrap(), RaftRole::Follower);
    }

    #[test]
    fn split_brain_lease_guard_and_heartbeat_renewal() {
        let cfg = RaftConfig::default();
        let mut leader = RaftNode::new(1, cfg, 0.0).unwrap();
        let mut follower = RaftNode::new(2, cfg, 0.0).unwrap();
        let req = leader.start_election(1.5).unwrap();
        let rep = follower.handle_vote_request(req, 1.55).unwrap();
        assert_eq!(
            leader.receive_vote_reply(rep, 1.6).unwrap(),
            RaftRole::Leader
        );
        let hb = leader.emit_heartbeat(2.0, 7).unwrap();
        let ack = follower.receive_heartbeat(hb, 2.05).unwrap();
        let lease = leader.record_heartbeat_ack(ack, 2.1).unwrap();
        assert!(lease.is_valid);
        let hijack = VoteRequest {
            term: 9,
            candidate_id: 3,
            last_log_index: 99,
            last_log_term: 9,
        };
        let blocked = follower.handle_vote_request(hijack, 2.5).unwrap();
        assert!(!blocked.vote_granted);
        assert_eq!(blocked.term, 1);
        let expired = follower.handle_vote_request(hijack, 3.3).unwrap();
        assert!(expired.vote_granted);
        assert_eq!(leader.tick(3.25).unwrap(), RaftRole::Follower);
        assert!(!leader.lease_status(3.25).unwrap().is_valid);
        assert!(!follower.is_election_timed_out(3.6).unwrap());
        assert!(follower.is_election_timed_out(4.85).unwrap());
    }

    #[test]
    fn leader_lease_uses_leader_clock_with_drift_margin() {
        let cfg = RaftConfig::default();
        let mut n1 = RaftNode::new(1, cfg, 0.0).unwrap();
        let mut n2 = RaftNode::new(2, cfg, 10.0).unwrap();
        let mut n3 = RaftNode::new(3, cfg, 10.0).unwrap();
        let req = n1.start_election(1.5).unwrap();
        let vote = n2.handle_vote_request(req, 11.55).unwrap();
        assert_eq!(n1.receive_vote_reply(vote, 1.6).unwrap(), RaftRole::Leader);
        let hb = n1.emit_heartbeat(2.0, 0).unwrap();
        let ack2 = n2.receive_heartbeat(hb, 12.05).unwrap();
        let ack3 = n3.receive_heartbeat(hb, 12.05).unwrap();
        n1.record_heartbeat_ack(ack2, 2.1).unwrap();
        let lease = n1.record_heartbeat_ack(ack3, 2.1).unwrap();
        assert!(lease.is_valid);
        assert!(lease.remaining_s < cfg.lease_duration_s - 0.1);
        assert_eq!(n1.tick(3.2).unwrap(), RaftRole::Follower);

        let mut fast = RaftNode::new(1, cfg, 20.0).unwrap();
        let mut slow2 = RaftNode::new(2, cfg, 0.0).unwrap();
        let mut slow3 = RaftNode::new(3, cfg, 0.0).unwrap();
        let req = fast.start_election(21.5).unwrap();
        let vote = slow2.handle_vote_request(req, 1.55).unwrap();
        fast.receive_vote_reply(vote, 21.6).unwrap();
        let hb = fast.emit_heartbeat(22.0, 0).unwrap();
        let ack2 = slow2.receive_heartbeat(hb, 2.05).unwrap();
        let ack3 = slow3.receive_heartbeat(hb, 2.05).unwrap();
        fast.record_heartbeat_ack(ack2, 22.1).unwrap();
        let lease = fast.record_heartbeat_ack(ack3, 22.1).unwrap();
        assert!(lease.is_valid);
        assert_eq!(fast.tick(22.1).unwrap(), RaftRole::Leader);
    }
}
