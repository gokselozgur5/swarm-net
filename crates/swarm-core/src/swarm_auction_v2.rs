//! Multi-item combinatorial task bundle auction with battery-aware costing.

use std::collections::{BTreeMap, HashSet};

/// Errors returned by combinatorial auction configuration and solving.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AuctionError {
    InvalidConfig,
    InvalidInput,
    DuplicateId,
    InfeasibleBundle,
}

/// Costing and constraint configuration for combinatorial bundle auctions.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AuctionConfig {
    pub travel_cost_per_meter: f64,
    pub battery_penalty_weight: f64,
    pub min_battery_pct: f64,
    pub low_battery_threshold_pct: f64,
    pub max_bundle_size: usize,
}

impl Default for AuctionConfig {
    fn default() -> Self {
        Self {
            travel_cost_per_meter: 0.05,
            battery_penalty_weight: 25.0,
            min_battery_pct: 15.0,
            low_battery_threshold_pct: 35.0,
            max_bundle_size: 4,
        }
    }
}

/// Agent state and energy parameters participating in bundle auctions.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AuctionAgent {
    pub id: u32,
    pub position: [f64; 3],
    pub battery_pct: f64,
    pub energy_per_meter_pct: f64,
    pub max_bundle_size: usize,
}

/// Task item eligible for combinatorial bundle allocation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AuctionTask {
    pub id: u32,
    pub position: [f64; 3],
    pub reward: f64,
    pub energy_cost_pct: f64,
    pub conflict_group: Option<u32>,
}

/// Cost and net utility breakdown for an evaluated agent task bundle.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BundleEvaluation {
    pub total_distance_m: f64,
    pub travel_cost: f64,
    pub energy_used_pct: f64,
    pub remaining_battery_pct: f64,
    pub battery_penalty: f64,
    pub gross_reward: f64,
    pub net_value: f64,
}

/// Candidate combinatorial bid offered by an agent for an ordered task bundle.
#[derive(Debug, Clone, PartialEq)]
pub struct BundleBid {
    pub agent_id: u32,
    pub task_ids: Vec<u32>,
    pub travel_cost: f64,
    pub battery_penalty: f64,
    pub gross_reward: f64,
    pub net_value: f64,
    pub remaining_battery_pct: f64,
}

/// Final conflict-free assignment outcome of a combinatorial auction round.
#[derive(Debug, Clone, PartialEq)]
pub struct AuctionOutcome {
    pub winners: Vec<BundleBid>,
    pub unassigned_tasks: Vec<u32>,
    pub total_net_value: f64,
    pub total_travel_cost: f64,
    pub total_battery_penalty: f64,
}

fn is_finite_pos(pos: [f64; 3]) -> bool {
    pos.iter().all(|v| v.is_finite())
}

impl AuctionConfig {
    /// Validates non-negative weights, bounded reserve thresholds, and bundle cap.
    pub fn validate(&self) -> Result<(), AuctionError> {
        let valid_weights = self.travel_cost_per_meter.is_finite()
            && self.travel_cost_per_meter >= 0.0
            && self.battery_penalty_weight.is_finite()
            && self.battery_penalty_weight >= 0.0;
        let valid_battery = self.min_battery_pct.is_finite()
            && self.low_battery_threshold_pct.is_finite()
            && (0.0..=100.0).contains(&self.min_battery_pct)
            && self.low_battery_threshold_pct >= self.min_battery_pct
            && self.low_battery_threshold_pct <= 100.0;
        if !valid_weights || !valid_battery || self.max_bundle_size == 0 {
            return Err(AuctionError::InvalidConfig);
        }
        Ok(())
    }
}

impl AuctionAgent {
    /// Validates finite coordinates, battery range, energy rate, and bundle limit.
    pub fn validate(&self) -> Result<(), AuctionError> {
        let valid = is_finite_pos(self.position)
            && self.battery_pct.is_finite()
            && (0.0..=100.0).contains(&self.battery_pct)
            && self.energy_per_meter_pct.is_finite()
            && self.energy_per_meter_pct >= 0.0
            && self.max_bundle_size > 0;
        if !valid {
            return Err(AuctionError::InvalidInput);
        }
        Ok(())
    }
}

impl AuctionTask {
    /// Validates finite coordinates, non-negative reward, and energy consumption.
    pub fn validate(&self) -> Result<(), AuctionError> {
        let valid = is_finite_pos(self.position)
            && self.reward.is_finite()
            && self.reward >= 0.0
            && self.energy_cost_pct.is_finite()
            && self.energy_cost_pct >= 0.0;
        if !valid {
            return Err(AuctionError::InvalidInput);
        }
        Ok(())
    }
}

/// Computes Euclidean distance in meters between two 3D points.
pub fn distance_3d(a: [f64; 3], b: [f64; 3]) -> f64 {
    let dx = a[0] - b[0];
    let dy = a[1] - b[1];
    let dz = a[2] - b[2];
    (dx * dx + dy * dy + dz * dz).sqrt()
}

/// Computes nonlinear battery depletion and low-reserve penalty.
pub fn compute_battery_penalty(
    initial_pct: f64,
    remaining_pct: f64,
    config: &AuctionConfig,
) -> f64 {
    let used = (initial_pct - remaining_pct).max(0.0);
    let depletion_ratio = used / initial_pct.max(1.0);
    let reserve_deficit = (config.low_battery_threshold_pct - remaining_pct).max(0.0);
    let reserve_span = (config.low_battery_threshold_pct - config.min_battery_pct).max(1.0);
    let reserve_term = (reserve_deficit / reserve_span).powi(2);
    config.battery_penalty_weight * (depletion_ratio + reserve_term)
}

/// Evaluates route travel cost, battery penalty, and net value for an ordered task bundle.
pub fn evaluate_bundle(
    agent: &AuctionAgent,
    bundle: &[AuctionTask],
    config: &AuctionConfig,
) -> Result<BundleEvaluation, AuctionError> {
    config.validate()?;
    agent.validate()?;
    let cap = agent.max_bundle_size.min(config.max_bundle_size);
    if bundle.is_empty() {
        return Err(AuctionError::InvalidInput);
    }
    if bundle.len() > cap {
        return Err(AuctionError::InfeasibleBundle);
    }
    let (mut cursor, mut dist, mut energy, mut reward) = (agent.position, 0.0, 0.0, 0.0);
    let (mut seen_ids, mut seen_groups) = (HashSet::new(), HashSet::new());
    for task in bundle {
        task.validate()?;
        if !seen_ids.insert(task.id) {
            return Err(AuctionError::DuplicateId);
        }
        if task.conflict_group.is_some_and(|g| !seen_groups.insert(g)) {
            return Err(AuctionError::InfeasibleBundle);
        }
        let leg = distance_3d(cursor, task.position);
        dist += leg;
        energy += leg * agent.energy_per_meter_pct + task.energy_cost_pct;
        reward += task.reward;
        cursor = task.position;
    }
    let remaining = agent.battery_pct - energy;
    if remaining < config.min_battery_pct {
        return Err(AuctionError::InfeasibleBundle);
    }
    let travel_cost = dist * config.travel_cost_per_meter;
    let battery_penalty = compute_battery_penalty(agent.battery_pct, remaining, config);
    Ok(BundleEvaluation {
        total_distance_m: dist,
        travel_cost,
        energy_used_pct: energy,
        remaining_battery_pct: remaining,
        battery_penalty,
        gross_reward: reward,
        net_value: reward - travel_cost - battery_penalty,
    })
}

/// Computes the marginal net value gained by appending a candidate task to a bundle.
pub fn marginal_task_value(
    agent: &AuctionAgent,
    current_bundle: &[AuctionTask],
    candidate: &AuctionTask,
    config: &AuctionConfig,
) -> Result<f64, AuctionError> {
    if current_bundle.is_empty() {
        return Ok(evaluate_bundle(agent, &[*candidate], config)?.net_value);
    }
    let base = evaluate_bundle(agent, current_bundle, config)?.net_value;
    let mut extended = current_bundle.to_vec();
    extended.push(*candidate);
    let updated = evaluate_bundle(agent, &extended, config)?.net_value;
    Ok(updated - base)
}

fn to_bundle_bid(agent_id: u32, bundle: &[AuctionTask], eval: BundleEvaluation) -> BundleBid {
    BundleBid {
        agent_id,
        task_ids: bundle.iter().map(|t| t.id).collect(),
        travel_cost: eval.travel_cost,
        battery_penalty: eval.battery_penalty,
        gross_reward: eval.gross_reward,
        net_value: eval.net_value,
        remaining_battery_pct: eval.remaining_battery_pct,
    }
}

/// Generates positive-value singleton and marginal-greedy bundle bids for one agent.
pub fn build_agent_bids(
    agent: &AuctionAgent,
    tasks: &[AuctionTask],
    config: &AuctionConfig,
) -> Result<Vec<BundleBid>, AuctionError> {
    config.validate()?;
    agent.validate()?;
    let mut seen_task_ids = HashSet::new();
    let mut bids = Vec::new();
    for task in tasks {
        task.validate()?;
        if !seen_task_ids.insert(task.id) {
            return Err(AuctionError::DuplicateId);
        }
        if let Ok(eval) = evaluate_bundle(agent, &[*task], config) {
            if eval.net_value > 0.0 {
                bids.push(to_bundle_bid(agent.id, &[*task], eval));
            }
        }
    }
    let cap = agent.max_bundle_size.min(config.max_bundle_size);
    let mut current: Vec<AuctionTask> = Vec::new();
    while current.len() < cap {
        let mut best: Option<(AuctionTask, f64)> = None;
        for task in tasks {
            if current.iter().any(|t| t.id == task.id) {
                continue;
            }
            if let Ok(marginal) = marginal_task_value(agent, &current, task, config) {
                if marginal > 0.0
                    && best
                        .is_none_or(|(bt, bm)| marginal > bm || (marginal == bm && task.id < bt.id))
                {
                    best = Some((*task, marginal));
                }
            }
        }
        let Some((next_task, _)) = best else { break };
        current.push(next_task);
        if current.len() > 1 {
            if let Ok(eval) = evaluate_bundle(agent, &current, config) {
                if eval.net_value > 0.0 {
                    bids.push(to_bundle_bid(agent.id, &current, eval));
                }
            }
        }
    }
    Ok(bids)
}

fn is_bid_compatible(
    bid: &BundleBid,
    task_groups: &BTreeMap<u32, Option<u32>>,
    used_agents: &HashSet<u32>,
    used_tasks: &HashSet<u32>,
    used_groups: &HashSet<u32>,
) -> Result<bool, AuctionError> {
    if bid.task_ids.is_empty() || !bid.net_value.is_finite() {
        return Err(AuctionError::InvalidInput);
    }
    if bid.net_value <= 0.0 || used_agents.contains(&bid.agent_id) {
        return Ok(false);
    }
    let (mut local_tasks, mut local_groups) = (HashSet::new(), HashSet::new());
    for tid in &bid.task_ids {
        let group = task_groups.get(tid).ok_or(AuctionError::InvalidInput)?;
        if !local_tasks.insert(*tid) || used_tasks.contains(tid) {
            return Ok(false);
        }
        if let Some(g) = group {
            if !local_groups.insert(*g) || used_groups.contains(g) {
                return Ok(false);
            }
        }
    }
    Ok(true)
}

/// Solves conflict-free winner determination by ranking positive bids by net value.
pub fn solve_winner_determination(
    bids: &[BundleBid],
    tasks: &[AuctionTask],
) -> Result<AuctionOutcome, AuctionError> {
    let mut task_groups = BTreeMap::new();
    for task in tasks {
        task.validate()?;
        if task_groups.insert(task.id, task.conflict_group).is_some() {
            return Err(AuctionError::DuplicateId);
        }
    }
    let mut ranked: Vec<&BundleBid> = bids.iter().collect();
    ranked.sort_by(|a, b| {
        b.net_value
            .total_cmp(&a.net_value)
            .then_with(|| a.travel_cost.total_cmp(&b.travel_cost))
            .then_with(|| a.agent_id.cmp(&b.agent_id))
            .then_with(|| a.task_ids.cmp(&b.task_ids))
    });
    let (mut used_agents, mut used_tasks, mut used_groups) =
        (HashSet::new(), HashSet::new(), HashSet::new());
    let mut winners = Vec::new();
    for bid in ranked {
        if is_bid_compatible(bid, &task_groups, &used_agents, &used_tasks, &used_groups)? {
            used_agents.insert(bid.agent_id);
            for tid in &bid.task_ids {
                used_tasks.insert(*tid);
                if let Some(g) = task_groups[tid] {
                    used_groups.insert(g);
                }
            }
            winners.push(bid.clone());
        }
    }
    let unassigned_tasks = task_groups
        .keys()
        .copied()
        .filter(|id| !used_tasks.contains(id))
        .collect();
    Ok(AuctionOutcome {
        total_net_value: winners.iter().map(|b| b.net_value).sum(),
        total_travel_cost: winners.iter().map(|b| b.travel_cost).sum(),
        total_battery_penalty: winners.iter().map(|b| b.battery_penalty).sum(),
        winners,
        unassigned_tasks,
    })
}

/// Runs end-to-end combinatorial bundle generation and conflict-free winner determination.
pub fn run_combinatorial_auction(
    agents: &[AuctionAgent],
    tasks: &[AuctionTask],
    config: &AuctionConfig,
) -> Result<AuctionOutcome, AuctionError> {
    config.validate()?;
    let mut seen_agents = HashSet::new();
    let mut all_bids = Vec::new();
    for agent in agents {
        agent.validate()?;
        if !seen_agents.insert(agent.id) {
            return Err(AuctionError::DuplicateId);
        }
        all_bids.extend(build_agent_bids(agent, tasks, config)?);
    }
    solve_winner_determination(&all_bids, tasks)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn make_agent(id: u32, x: f64, battery_pct: f64) -> AuctionAgent {
        AuctionAgent {
            id,
            position: [x, 0.0, 0.0],
            battery_pct,
            energy_per_meter_pct: 0.1,
            max_bundle_size: 3,
        }
    }

    fn make_task(id: u32, x: f64, reward: f64, group: Option<u32>) -> AuctionTask {
        AuctionTask {
            id,
            position: [x, 0.0, 0.0],
            reward,
            energy_cost_pct: 5.0,
            conflict_group: group,
        }
    }

    #[test]
    fn config_and_entity_validation_rejects_invalid_inputs() {
        let bad_cfg = AuctionConfig {
            low_battery_threshold_pct: 10.0,
            min_battery_pct: 20.0,
            ..Default::default()
        };
        assert_eq!(bad_cfg.validate(), Err(AuctionError::InvalidConfig));
        let bad_agent = AuctionAgent {
            max_bundle_size: 0,
            ..make_agent(1, 0.0, 80.0)
        };
        assert_eq!(bad_agent.validate(), Err(AuctionError::InvalidInput));
        let bad_task = make_task(1, f64::NAN, 10.0, None);
        assert_eq!(bad_task.validate(), Err(AuctionError::InvalidInput));
    }

    #[test]
    fn bundle_cost_penalizes_travel_and_low_battery_reserve() {
        let cfg = AuctionConfig::default();
        let high = make_agent(1, 0.0, 90.0);
        let low = make_agent(2, 0.0, 35.0);
        let bundle = [
            make_task(10, 50.0, 100.0, None),
            make_task(11, 80.0, 100.0, None),
        ];
        let eval_high = evaluate_bundle(&high, &bundle, &cfg).expect("high battery feasible");
        let eval_low = evaluate_bundle(&low, &bundle, &cfg).expect("low battery feasible");
        assert!((eval_high.total_distance_m - 80.0).abs() < 1e-9);
        assert!((eval_high.travel_cost - 4.0).abs() < 1e-9);
        assert!(eval_low.battery_penalty > eval_high.battery_penalty);
        assert!(eval_high.net_value > eval_low.net_value);
        let drained = make_agent(3, 0.0, 20.0);
        assert_eq!(
            evaluate_bundle(&drained, &bundle, &cfg),
            Err(AuctionError::InfeasibleBundle)
        );
    }

    #[test]
    fn marginal_value_reflects_route_extension_and_conflicts() {
        let cfg = AuctionConfig::default();
        let agent = make_agent(1, 0.0, 95.0);
        let t1 = make_task(1, 20.0, 60.0, Some(7));
        let t2 = make_task(2, 40.0, 60.0, None);
        let t3_conflict = make_task(3, 25.0, 80.0, Some(7));
        let m1 = marginal_task_value(&agent, &[], &t1, &cfg).expect("singleton");
        let m2 = marginal_task_value(&agent, &[t1], &t2, &cfg).expect("extension");
        assert!(m1 > 0.0 && m2 > 0.0);
        assert_eq!(
            marginal_task_value(&agent, &[t1], &t3_conflict, &cfg),
            Err(AuctionError::InfeasibleBundle)
        );
    }

    #[test]
    fn build_agent_bids_respects_bundle_cap_and_conflict_groups() {
        let cfg = AuctionConfig {
            max_bundle_size: 2,
            ..Default::default()
        };
        let agent = make_agent(1, 0.0, 95.0);
        let tasks = [
            make_task(1, 10.0, 50.0, Some(1)),
            make_task(2, 15.0, 45.0, Some(1)),
            make_task(3, 30.0, 55.0, None),
            make_task(4, 50.0, 52.0, None),
        ];
        let bids = build_agent_bids(&agent, &tasks, &cfg).expect("bids");
        assert!(bids
            .iter()
            .all(|b| b.task_ids.len() <= 2 && b.net_value > 0.0));
        assert!(bids.iter().any(|b| b.task_ids.len() == 2));
        assert!(!bids
            .iter()
            .any(|b| b.task_ids.contains(&1) && b.task_ids.contains(&2)));
    }

    #[test]
    fn winner_determination_enforces_agent_task_and_group_disjointness() {
        let tasks = [
            make_task(1, 10.0, 50.0, Some(9)),
            make_task(2, 20.0, 50.0, Some(9)),
            make_task(3, 30.0, 50.0, None),
        ];
        let bids = vec![
            BundleBid {
                agent_id: 1,
                task_ids: vec![1, 3],
                travel_cost: 2.0,
                battery_penalty: 1.0,
                gross_reward: 100.0,
                net_value: 97.0,
                remaining_battery_pct: 80.0,
            },
            BundleBid {
                agent_id: 2,
                task_ids: vec![2],
                travel_cost: 1.0,
                battery_penalty: 1.0,
                gross_reward: 50.0,
                net_value: 48.0,
                remaining_battery_pct: 85.0,
            },
            BundleBid {
                agent_id: 1,
                task_ids: vec![2],
                travel_cost: 1.0,
                battery_penalty: 1.0,
                gross_reward: 50.0,
                net_value: 45.0,
                remaining_battery_pct: 85.0,
            },
            BundleBid {
                agent_id: 3,
                task_ids: vec![3],
                travel_cost: 1.0,
                battery_penalty: 1.0,
                gross_reward: 50.0,
                net_value: 40.0,
                remaining_battery_pct: 85.0,
            },
        ];
        let outcome = solve_winner_determination(&bids, &tasks).expect("outcome");
        assert_eq!(outcome.winners.len(), 1);
        assert_eq!(outcome.winners[0].agent_id, 1);
        assert_eq!(outcome.winners[0].task_ids, vec![1, 3]);
        assert_eq!(outcome.unassigned_tasks, vec![2]);
    }

    #[test]
    fn run_combinatorial_auction_assigns_disjoint_bundles_end_to_end() {
        let cfg = AuctionConfig {
            max_bundle_size: 2,
            ..Default::default()
        };
        let agents = [make_agent(1, 0.0, 95.0), make_agent(2, 100.0, 95.0)];
        let tasks = [
            make_task(10, 5.0, 60.0, None),
            make_task(11, 10.0, 60.0, None),
            make_task(20, 95.0, 60.0, None),
            make_task(21, 105.0, 60.0, None),
        ];
        let outcome = run_combinatorial_auction(&agents, &tasks, &cfg).expect("auction");
        assert_eq!(outcome.winners.len(), 2);
        assert!(outcome.unassigned_tasks.is_empty());
        assert!(outcome.total_net_value > 0.0);
        assert_eq!(
            run_combinatorial_auction(&[agents[0], agents[0]], &tasks, &cfg),
            Err(AuctionError::DuplicateId)
        );
    }
}
