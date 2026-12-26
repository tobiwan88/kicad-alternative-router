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
    pub rows: bool,
    pub grid_snap: bool,
    pub soft_probe: bool,
    pub spur_prune: bool,
    pub depart_layers: usize,
    pub lanes: bool,
    pub site_shield: u32,
    pub dru_hs: bool,
    pub fair_pass2: bool,
    pub crossing_probe: bool,
    pub hs_pairs: bool,
    pub tuning_delay: bool,
    pub plane_islands: bool,
    pub snap_tracks: bool,
    pub shove_depth: u8,
    pub window_v2: bool,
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
    #[serde(default)]
    pub spurs_pruned: usize,
    #[serde(default)]
    pub grid_snapped: bool,
    #[serde(default)]
    pub lane_ports: usize,
    #[serde(default)]
    pub p2_cap_hit: usize,
    #[serde(default)]
    pub p2_no_path: usize,
    #[serde(default)]
    pub pass1_ms: f64,
    #[serde(default)]
    pub pass2_ms: f64,
    #[serde(default)]
    pub evict_ms: f64,
    #[serde(default)]
    pub finalize_ms: f64,
    #[serde(default)]
    pub shove_tried: usize,
    #[serde(default)]
    pub shove_ok: usize,
    #[serde(default)]
    pub plane_islands_stitched: usize,
}
