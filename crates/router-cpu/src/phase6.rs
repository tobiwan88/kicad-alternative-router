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

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct StampParts {
    pub radii: bool,
    pub margins: bool,
    pub start: bool,
    pub boundary: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ThermalDogbone {
    Off,
    Minimum,
    Fixed,
    Expanded,
}

#[derive(Debug, Clone)]
pub struct Phase6Config {
    pub access: AccessMode,
    pub reserve_cost: u32,
    pub access_evict: bool,
    pub roi_stamp: bool,
    pub final_masks: bool,
    pub exact_stamps: bool,
    pub stamp_parts: StampParts,
    pub fixed_rounds: Option<usize>,
    pub rows: bool,
    pub row_jogs: bool,
    pub alternate_bend: bool,
    pub window_pin_vias: bool,
    pub window_guard_pairs: bool,
    pub window_soft_cross: bool,
    pub window_merge_chains: bool,
    pub window_net_evict: bool,
    pub window_fine_pitch: bool,
    pub layer_swap_2l: bool,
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
    pub plane_contacted_only: bool,
    pub plane_reconnect: bool,
    pub thermal_exit_cost: u16,
    pub thermal_dogbone: ThermalDogbone,
    pub trace_thermals: bool,
    pub thermal_relief: bool,
    pub thermal_anchor: bool,
    pub thermal_bridge: bool,
    pub retry_unrouted: bool,
    pub escape_repair: bool,
    pub qfn_repair: bool,
    pub strict_smd_relocate: bool,
    pub early_net: Option<String>,
    pub skip_island_stitching: bool,
    pub snap_tracks: bool,
    pub shove_depth: u8,
    pub window_v2: bool,
}

impl Default for Phase6Config {
    fn default() -> Self {
        Self {
            access: AccessMode::Assigned,
            reserve_cost: 300,
            access_evict: false,
            roi_stamp: true,
            final_masks: false,
            exact_stamps: false,
            stamp_parts: StampParts::default(),
            fixed_rounds: None,
            rows: true,
            row_jogs: false,
            alternate_bend: false,
            window_pin_vias: false,
            window_guard_pairs: false,
            window_soft_cross: false,
            window_merge_chains: false,
            window_net_evict: false,
            window_fine_pitch: false,
            layer_swap_2l: false,
            grid_snap: true,
            soft_probe: true,
            spur_prune: true,
            depart_layers: 0,
            lanes: true,
            site_shield: 40,
            dru_hs: false,
            fair_pass2: true,
            crossing_probe: true,
            hs_pairs: false,
            tuning_delay: false,
            thermal_exit_cost: 0,
            thermal_dogbone: ThermalDogbone::Off,
            trace_thermals: false,
            thermal_relief: false,
            thermal_anchor: false,
            thermal_bridge: false,
            retry_unrouted: false,
            escape_repair: false,
            qfn_repair: false,
            strict_smd_relocate: false,
            early_net: None,
            skip_island_stitching: false,
            plane_islands: true,
            plane_contacted_only: false,
            plane_reconnect: false,
            snap_tracks: true,
            shove_depth: 3,
            window_v2: true,
        }
    }
}

impl StampParts {
    pub(crate) fn resolve(self, exact: bool) -> Self {
        StampParts {
            radii: exact || self.radii,
            margins: exact || self.margins,
            start: exact || self.start,
            boundary: self.boundary,
        }
    }
}

impl Phase6Config {
    pub fn stamps(&self) -> StampParts {
        self.stamp_parts.resolve(self.exact_stamps)
    }

    pub(crate) fn plane_guard_mode(&self) -> crate::plane::GuardMode {
        if self.plane_contacted_only {
            crate::plane::GuardMode::ContactedCopper
        } else {
            crate::plane::GuardMode::AllFragments
        }
    }

    pub const fn off() -> Self {
        Self {
            access: AccessMode::Off,
            reserve_cost: 0,
            access_evict: false,
            roi_stamp: false,
            final_masks: false,
            exact_stamps: false,
            stamp_parts: StampParts {
                radii: false,
                margins: false,
                start: false,
                boundary: false,
            },
            fixed_rounds: None,
            rows: false,
            row_jogs: false,
            alternate_bend: false,
            window_pin_vias: false,
            window_guard_pairs: false,
            window_soft_cross: false,
            window_merge_chains: false,
            window_net_evict: false,
            window_fine_pitch: false,
            layer_swap_2l: false,
            grid_snap: false,
            soft_probe: false,
            spur_prune: false,
            depart_layers: 0,
            lanes: false,
            site_shield: 0,
            dru_hs: false,
            fair_pass2: false,
            crossing_probe: false,
            hs_pairs: false,
            tuning_delay: false,
            thermal_exit_cost: 0,
            thermal_dogbone: ThermalDogbone::Off,
            trace_thermals: false,
            thermal_relief: false,
            thermal_anchor: false,
            thermal_bridge: false,
            retry_unrouted: false,
            escape_repair: false,
            qfn_repair: false,
            strict_smd_relocate: false,
            early_net: None,
            skip_island_stitching: false,
            plane_islands: false,
            plane_contacted_only: false,
            plane_reconnect: false,
            snap_tracks: false,
            shove_depth: 0,
            window_v2: false,
        }
    }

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
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub thermal_trace: Option<Vec<crate::ThermalObservation>>,
    #[serde(default)]
    pub relief_detours: usize,
    #[serde(default)]
    pub thermal_anchors: usize,
    #[serde(default)]
    pub thermal_bridges: usize,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub early_result: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub early_trial: Option<crate::plane::trial::Trial>,
    #[serde(default, skip_serializing_if = "std::collections::BTreeMap::is_empty")]
    pub unrouted_retries: std::collections::BTreeMap<String, String>,
    #[serde(default, skip_serializing_if = "std::collections::BTreeMap::is_empty")]
    pub escape_repairs: std::collections::BTreeMap<String, String>,
    #[serde(default, skip_serializing_if = "std::collections::BTreeMap::is_empty")]
    pub anchor_rejections: std::collections::BTreeMap<String, usize>,
    #[serde(default, skip_serializing_if = "std::collections::BTreeMap::is_empty")]
    pub joint_rejections: std::collections::BTreeMap<String, usize>,
    #[serde(default)]
    pub relief_rejections: std::collections::BTreeMap<String, usize>,
    pub arrays: usize,
    pub access_pads: usize,
    pub assigned: usize,
    pub unassigned: usize,
    pub access_vias_used: usize,
    #[serde(default)]
    pub thermal_penalized_candidates: usize,
    #[serde(default)]
    pub thermal_assignment_at_risk: Option<u32>,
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
    pub final_mask_pending: usize,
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
    #[serde(default)]
    pub plane_reconnects: usize,
}
