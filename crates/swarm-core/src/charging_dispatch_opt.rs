//! Priority-weighted low-battery drone-to-dock dispatch optimizer.

/// Low-battery drone requesting a charging dock slot.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DroneChargeDemand {
    pub drone_id: u32,
    pub pos: [f64; 2],
    pub soc: f64,
    pub priority: f64,
}

/// Charging dock with planar position and free slot count.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ChargingDock {
    pub dock_id: u32,
    pub pos: [f64; 2],
    pub available_slots: usize,
}

/// Weights and thresholds for dispatch cost calculation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DispatchConfig {
    pub travel_weight: f64,
    pub urgency_weight: f64,
    pub max_soc: f64,
}

impl Default for DispatchConfig {
    fn default() -> Self {
        Self {
            travel_weight: 1.0,
            urgency_weight: 10.0,
            max_soc: 0.35,
        }
    }
}

/// Single drone-to-dock assignment with its weighted cost.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DispatchAssignment {
    pub drone_id: u32,
    pub dock_id: u32,
    pub cost: f64,
}

/// Complete dispatch plan with assignments and unassigned drones.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct DispatchPlan {
    pub assignments: Vec<DispatchAssignment>,
    pub unassigned_drones: Vec<u32>,
    pub total_cost: f64,
}
