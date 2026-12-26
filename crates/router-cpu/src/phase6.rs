use serde::Deserialize;
use serde::Serialize;
use std::time::Instant;

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum AccessMode {
    #[default]
    Off,
    Ports,
    Assigned,
}

#[derive(Debug, Clone, Default)]
pub struct Phase6Config {
    pub access: AccessMode,
    pub reserve_cost: u32,
    pub access_evict: bool,
    pub roi_stamp: bool,
    pub fixed_rounds: Option<usize>,
}

impl Phase6Config {
    pub fn clock_s(&self, t: Instant) -> f64 {
        if self.fixed_rounds.is_some() {
            0.0
        } else {
            t.elapsed().as_secs_f64()
        }
    }
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Phase6Stats {
    pub arrays: usize,
    pub access_pads: usize,
    pub assigned: usize,
    pub unassigned: usize,
    pub access_vias_used: usize,
    pub p2_static_blocked: usize,
    pub p2_capped: usize,
    pub p2_over_limit: usize,
    pub p2_budget_skipped: usize,
    pub evict_tried: usize,
    pub evict_ok: usize,
}
